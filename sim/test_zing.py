"""Zing MuJoCo smoke tests: load, LQR balance with push, fixed-base grip + full swing with the heaviest box, 1.5 kg.
The robot as it is now: the CAD export plus robot.py."""

import numpy as np, mujoco, scipy.linalg as sl
import os, sys
import robot

KG = 1.5
# python sim/test_zing.py [other.xml]   e.g. ../ming/sim/ming.xml
XML = (
    os.path.abspath(sys.argv[1])
    if len(sys.argv) > 1
    else os.path.join(os.path.dirname(os.path.abspath(__file__)), "zing.xml")
)


def load(fixed=False, box=True):
    s = robot.load(XML)
    if fixed:
        s.delete(s.joint("root"))
    if not box:
        s.delete(s.body("box"))
    m = s.compile()
    if box:
        b = m.body("box").id
        m.body_inertia[b] *= KG / m.body_mass[b]
        m.body_mass[b] = KG
    return m, mujoco.MjData(m)


# ---------- 1. load + sensors
m, d = load()
print(
    f"1) loaded: nbody={m.nbody} nq={m.nq} nu={m.nu} nsensor={m.nsensor}; robot mass {sum(m.body_mass[1 : m.body('box').id]):.3f} kg"
)
mujoco.mj_forward(m, d)
for n in ("imu_quat", "imu_acc", "tof_front"):
    print(f"   {n}: {np.round(d.sensor(n).data, 3)}")

# ---------- 2. LQR balance (no box), arms forward
m, d = load(box=False)
wid = [m.actuator(n).id for n in ("wheel_L", "wheel_R")]


def set_pitch(th):
    mujoco.mj_resetData(m, d)
    d.qpos[3:7] = [np.cos(th / 2), 0, np.sin(th / 2), 0]  # rotate about +Y
    mujoco.mj_forward(m, d)
    # drop the robot so the wheels touch the floor
    zmin = min(
        d.geom_xpos[g][2] - m.geom_size[g][0]
        for g in range(m.ngeom)
        if m.geom_bodyid[g] in (m.body("wheel_L").id,) and m.geom_type[g] == mujoco.mjtGeom.mjGEOM_CYLINDER
    )
    d.qpos[2] -= zmin
    mujoco.mj_forward(m, d)


def com_offset():
    c = d.subtree_com[m.body("base").id]
    w = d.xpos[m.body("wheel_L").id]
    return c[0] - w[0]


lo, hi = -0.6, 0.6  # find lean where COM is over the wheel axle
for _ in range(50):
    th = (lo + hi) / 2
    set_pitch(th)
    if com_offset() > 0:
        hi = th
    else:
        lo = th
th0 = (lo + hi) / 2
set_pitch(th0)
q0 = d.qpos.copy()
print(f"2) equilibrium lean {np.degrees(th0):.2f} deg (COM over axle, arms forward, no box)")
d.ctrl[:] = 0
d.ctrl[m.actuator("swing").id] = 0
d.ctrl[m.actuator("squeeze").id] = 0
nv, nu = m.nv, m.nu
A = np.zeros((2 * nv + m.na, 2 * nv + m.na))
B = np.zeros((2 * nv + m.na, nu))
mujoco.mjd_transitionFD(m, d, 1e-6, True, A, B, None, None)
Bw = B[:, wid]
bid = m.body("base").id
# reduced state: base x, pitch, yaw positions; base x, pitch, yaw rates + wheel and swing rates + steering
J = lambda *names: [m.joint(n).dofadr[0] for n in names]
st = J("steer_L", "steer_R")
S = [0, 4, 5] + [nv + i for i in (0, 4, 5, *J("wheel_L", "wheel_R", "swing"))] + st + [nv + i for i in st]
Ar, Br = A[np.ix_(S, S)], Bw[S]
Q = np.diag([2, 50, 5, 1, 5, 1, 0.1, 0.1, 0.1, 0.1, 0.1, 0.1, 0.1])
R = np.eye(2) * 5.0
P = sl.solve_discrete_are(Ar, Br, Q, R)
Kr = np.linalg.solve(R + Br.T @ P @ Br, Br.T @ P @ Ar)
K = np.zeros((2, A.shape[0]))
K[:, S] = Kr
print(f"   LQR gains (pitch column): {np.round(Kr[:, 1], 2)}")


def run(T=6.0, push=None, record=None):
    d.qpos[:] = q0
    d.qvel[:] = 0
    d.time = 0
    mujoco.mj_forward(m, d)
    dq = np.zeros(nv)
    tilt = []
    for k in range(int(T / m.opt.timestep)):
        mujoco.mj_differentiatePos(m, dq, 1, q0, d.qpos)
        x = np.r_[dq, d.qvel]
        u = -K @ x
        d.ctrl[wid] = np.clip(u, -2, 2)
        d.xfrc_applied[bid] = 0
        if push and push[0] <= d.time < push[0] + 0.1:
            d.xfrc_applied[bid, 0] = push[1]
        mujoco.mj_step(m, d)
        R_ = d.xmat[bid].reshape(3, 3)
        tilt.append(np.degrees(np.arctan2(R_[0, 2], R_[2, 2])))
    return np.array(tilt), d.qpos[:3].copy()


for F in (10, 20, 40, 60, 80):
    tilt, pos = run(push=(2.0, F))
    up = np.all(np.abs(tilt - np.degrees(th0)) < 60)
    print(
        f"   push {F:>2} N for 0.1 s: max lean change {np.max(np.abs(tilt - np.degrees(th0))):.1f} deg, end drift x={pos[0]:+.2f} m -> {'STAYS UP' if up else 'FALLS'}"
    )
    assert up, f"fell after a {F} N push"

# ---------- 3. fixed base: grip box, swing arm through full range
m, d = load(fixed=True)
mujoco.mj_resetData(m, d)
mujoco.mj_forward(m, d)
sq, sw = m.actuator("squeeze").id, m.actuator("swing").id
box = m.body("box").id
aL = m.body("arm_L").id
dw = m.joint("swing").dofadr[0]
kp_sq = 3000.0
F_spec = 2 * 17.0  # spec: 17 N per pad
d.ctrl[sq] = F_spec / kp_sq
d.ctrl[sw] = 0.0  # squeeze from t=0 so the box never drops
for _ in range(1500):
    mujoco.mj_step(m, d)


def rel():  # box centre in arm frame
    R_ = d.xmat[aL].reshape(3, 3)
    return R_.T @ (d.xpos[box] - d.xpos[aL])


r0 = rel()
slip = 0
maxtau = 0
print(
    f"3) squeeze: slide {d.qpos[m.joint('slide_L').qposadr[0]] * 1000:.1f} mm, actuator force {d.actuator_force[sq]:.0f} N"
)
for target in np.r_[np.linspace(0, 3.316, 1500), np.linspace(3.316, -3.316, 3000), np.linspace(-3.316, 0, 1500)]:
    d.ctrl[sw] = target
    robot.arm_motor(m, d, sw, dw)
    mujoco.mj_step(m, d)
    slip = max(slip, np.linalg.norm(rel() - r0))
    maxtau = max(maxtau, abs(d.actuator_force[sw]))
q = np.degrees(d.qpos[m.joint("swing").qposadr[0]])
print(
    f"   full swing 0 -> +190 -> -190 -> 0 in 12 s: box slip in pads {slip * 1000:.1f} mm, peak swing torque {maxtau:.2f} Nm (limit 11.8), end q {q:.1f} deg"
)
print(f"   box held: {'YES' if slip < 0.01 else 'NO'}")
assert slip < 0.01, "box creeps in the grip"

# ---- grip margin: slip over a full swing vs squeeze force per pad
for Fpad in (17, 10, 8, 6, 4):
    m, d = load(fixed=True)
    mujoco.mj_resetData(m, d)
    d.ctrl[sq] = 2 * Fpad / kp_sq
    for _ in range(1500):
        mujoco.mj_step(m, d)
    r0 = rel()
    slip = 0
    for target in np.r_[np.linspace(0, 3.316, 1500), np.linspace(3.316, -3.316, 3000), np.linspace(-3.316, 0, 1500)]:
        d.ctrl[sw] = target
        robot.arm_motor(m, d, sw, dw)
        mujoco.mj_step(m, d)
        slip = max(slip, np.linalg.norm(rel() - r0))
        if slip > 0.1:
            break  # dropped
    print(f"   {Fpad:>2} N per pad: max box slip {slip * 1000:6.1f} mm -> {'held' if slip < 0.01 else 'SLIPS'}")
    assert (slip < 0.01) == (Fpad >= 8), "grip margin changed (1.5 kg box, mu 1: slips below 7.4 N per pad)"
