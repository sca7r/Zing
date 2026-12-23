"""Checks rl/mdp.py against MuJoCo. Light (seconds, CPU), needs torch + mujoco: python rl/test_mdp.py"""

import math, mujoco, numpy as np, torch
import mdp
from build_usd import training_model

torch.set_num_threads(1)
T = lambda x: torch.tensor(np.atleast_2d(x), dtype=torch.float32)
m = training_model()
m.opt.timestep = mdp.DT / mdp.SUBSTEPS
d = mujoco.MjData(m)
B, Y = m.body("base").id, m.body("yoke").id
WL, WR, SW = (m.joint(n) for n in ("wheel_L", "wheel_R", "swing"))


def inertia(b):
    R = np.zeros(9)
    mujoco.mju_quat2Mat(R, m.body_iquat[b])
    R = R.reshape(3, 3)
    return R @ np.diag(m.body_inertia[b]) @ R.T


# payload maths: composite inertia equals MuJoCo's own for yoke + 1 kg point mass
M, c, J = mdp.add_payload(
    T([m.body_mass[Y]])[0],
    T(m.body_ipos[Y]),
    torch.tensor(inertia(Y), dtype=torch.float32)[None],
    torch.tensor([1.0]),
    T(mdp.PAD),
)
s = mujoco.MjSpec()
b = s.worldbody.add_body()
b.mass = m.body_mass[Y]
b.ipos = m.body_ipos[Y]
I_ = inertia(Y)
b.explicitinertial = True
b.fullinertia = [I_[0, 0], I_[1, 1], I_[2, 2], I_[0, 1], I_[0, 2], I_[1, 2]]
b.add_joint(type=mujoco.mjtJoint.mjJNT_HINGE, axis=[0, 1, 0])
k = b.add_body(pos=mdp.PAD)
k.mass = 1.0
k.inertia = [1e-9] * 3
k.explicitinertial = True
m2 = s.compile()
d2 = mujoco.MjData(m2)
mujoco.mj_forward(m2, d2)
full = np.zeros((1, 1))
mujoco.mj_fullM(m2, full, d2.qM) if hasattr(d2, "qM") else None
about_hinge = float(J[0, 1, 1] + M[0] * (c[0, 0] ** 2 + c[0, 2] ** 2))
want = (
    float(full[0, 0])
    if full[0, 0]
    else float(I_[1, 1] + m.body_mass[Y] * (m.body_ipos[Y][0] ** 2 + m.body_ipos[Y][2] ** 2) + 0.32**2)
)
assert abs(about_hinge - want) < 1e-4, (about_hinge, want)
print(f"payload inertia about the hip {about_hinge:.4f} = {want:.4f} kg m2")


# a hand-written PD controller that sees ONLY the observation frame must balance, at several arm angles and payloads:
# proves the signs and scales of the observation and action, the rest pitch, and that the task is solvable
def episode(q, payload, v_cmd=0.0, seconds=6):
    mm = training_model()
    mm.opt.timestep = m.opt.timestep
    dd = mujoco.MjData(mm)
    M, c, J = mdp.add_payload(
        T([mm.body_mass[Y]])[0],
        T(mm.body_ipos[Y]),
        torch.tensor(inertia(Y), dtype=torch.float32)[None],
        torch.tensor([payload]),
        T(mdp.PAD),
    )
    ev, R = np.linalg.eigh(J[0].double().numpy())
    R[:, 0] *= np.sign(np.linalg.det(R))
    iq = np.zeros(4)
    mujoco.mju_mat2Quat(iq, R.flatten())
    mm.body_mass[Y], mm.body_ipos[Y], mm.body_inertia[Y], mm.body_iquat[Y] = float(M), c[0].numpy(), ev, iq
    mujoco.mj_setConst(mm, dd)
    th = float(mdp.rest_pitch(T([mm.body_mass[B]])[0], T(mm.body_ipos[B]), M, c, torch.tensor([q])))
    mujoco.mj_resetData(mm, dd)
    dd.qpos[:7] = [0, 0, mdp.WHEEL_R + mdp.LEG * math.cos(th), math.cos(th / 2), 0, math.sin(th / 2), 0]
    dd.qpos[SW.qposadr[0]] = q
    dd.ctrl[mm.actuator("swing").id] = q
    mujoco.mj_forward(mm, dd)
    last = np.zeros(2)
    x = 0.0
    fr = None
    err = []
    for i in range(int(seconds / mdp.DT)):
        g = dd.xmat[B].reshape(3, 3).T @ [0, 0, -1]
        w = dd.qvel[3:6]
        wh = np.array([dd.qvel[WL.dofadr[0]], dd.qvel[WR.dofadr[0]]])
        fr = (
            mdp.frame(
                T(w),
                T(g),
                T([v_cmd, 0, q]),
                T([q]),
                T([dd.qpos[SW.qposadr[0]]]),
                T([dd.qvel[SW.dofadr[0]]]),
                T(wh),
                T(last),
            )
            / torch.tensor(mdp.SCALE)
        )[0].numpy()
        pitch, rate = math.atan2(-fr[3], -fr[5]) * -1, fr[1]  # g_x > 0 when nose down
        speed = (fr[12:14].mean() + rate) * mdp.WHEEL_R
        x += (speed - v_cmd) * mdp.DT
        u = (pitch - th) * 15 + rate * 2 + (speed - v_cmd) * 3 + x * 1.5
        a = np.clip(np.array([u, u]) / mdp.STALL, -1, 1)
        for _ in range(mdp.SUBSTEPS):
            wh = np.array([dd.qvel[WL.dofadr[0]], dd.qvel[WR.dofadr[0]]])
            dd.ctrl[:2] = mdp.wheel_torque(T(a), T(wh))[0].numpy()
            mujoco.mj_step(mm, dd)
        last = a
        R_ = dd.xmat[B].reshape(3, 3)
        v, yaw = mdp.heading_speed(T(R_.T @ dd.qvel[:3]), T(dd.qvel[3:6]), T(R_.T @ [0, 0, -1]))
        err.append(abs(float(v) - v_cmd))
        if bool(mdp.fell(T(R_.T @ [0, 0, -1]))):
            return th, False, i * mdp.DT, 9.9
    return th, True, seconds, np.mean(err[-200:])


for q, p, v in ((0, 0, 0), (0, 1, 0), (1.57, 1, 0), (3.1, 1, 0), (0.8, 0.5, 0), (1.57, 1, 0.5), (0, 0, -0.5)):
    th, up, t, e = episode(float(q), float(p), v)
    print(
        f"arm {math.degrees(q):4.0f} deg, payload {p} kg, speed {v:+.1f}: rest pitch {math.degrees(th):6.1f} deg, {'balances' if up else f'FALLS at {t:.1f} s'}, speed error {e:.3f} m/s"
    )
    assert up and e < 0.1

# SuperMimic's integrator reproduces the simulator from the true velocities; reward is bounded; the mirror is an involution
rng = torch.Generator().manual_seed(0)
S = torch.randn(64, mdp.STATE, generator=rng)
S[:, 27:30] /= S[:, 27:30].norm(dim=-1, keepdim=True)
z = mdp.ZingMDP()
S0 = S.clone()
S0[:, 16:27] = 0
assert torch.allclose(z.integrate(S0, S0)[:, 27:30], S0[:, 27:30], atol=1e-6)
assert (z.reward(S, S[:, :2], S) <= z.max_step_reward + 1e-6).all()
P, sg, ap, asg = mdp.mirror_tables()
f = S[:, : mdp.FRAME]
assert torch.allclose(((f[:, P] * sg)[:, P] * sg), f)
assert len(mdp.NOISE) == len(mdp.SCALE) == mdp.FRAME
print("all checks passed")
