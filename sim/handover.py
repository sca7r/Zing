"""An operator hands Zing a box, tilted or not, and later takes it back. The robot only uses its own feedback plus the camera's view of the box.

    python3 sim/handover.py [N [pitch roll]]      N random trials; box tilted by up to +-pitch (nose up/down) and +-roll (sideways), degrees

take: grip, then the soft arm offers more and more lift until it rises a little: now it carries the box, whatever that weighs. It beeps or lights up, and the person lets go.
give: the person lifts the box slightly, the soft arm gives way; the robot keeps hold another 5.5 s so the person can get a proper grip, lets its lift go to 0, then opens. Hands gone again: it keeps the box.
The hand is ASSUMED: a spring of 400 N/m that trembles 3 mm; the person lets go 0.3 to 1.5 s after the beep.
Tried first: letting go when the box feels light. The last 2 to 3 N drown in the tremor, so nobody ever let go; a signal is needed.
"""

import math, os, sys
from pick import GRIP, HERE, LEG, R, REACH, SOFT, Eye, parcel
from control import DT, Balance
import mujoco, numpy as np

UP = math.radians(
    45
)  # arm angle for a handover: box 0.65 m above the floor, half the torque of a level arm, weight still easy to feel
HOLD = 5.5  # s the robot keeps hold after it feels the person's hands (owner: 5 to 6 s)


class Hand:
    """The operator's hands on the box: force and torque like a spring, taking whatever weight the robot leaves them."""

    def __init__(self, m, d, body):
        self.m, self.d, self.b, self.on, self.peak = m, d, m.body(body).id, 1.0, 0.0
        self.goal = None
        self.q = None
        self.letgo = False
        self.W = 9.81 * m.body_mass[self.b]
        self.carry = self.W

    def push(self, t, dt):
        d, b = self.d, self.b
        self.on = max(0.0, self.on - dt / 0.3) if self.letgo else min(1.0, self.on + dt / 0.5)
        shake = 0.003 * np.sin(2 * np.pi * np.array([1.1, 0.9, 1.3]) * t + [0, 1, 2])
        v = np.zeros(6)
        mujoco.mj_objectVelocity(self.m, d, mujoco.mjtObj.mjOBJ_BODY, b, v, 0)
        e = np.zeros(3)
        q = np.zeros(4)
        mujoco.mju_negQuat(q, d.xquat[b])
        mujoco.mju_mulQuat(q, self.q, q)
        mujoco.mju_quat2Vel(e, q, 1.0)
        F = 400 * (self.goal + shake - d.xpos[b]) - 20 * v[3:]
        self.carry += (np.clip(self.carry + 0.5 * F[2], 0, 1.5 * self.W) - self.carry) * dt / 0.3
        F[2] += self.carry
        F *= min(1, 40 / np.linalg.norm(F))
        self.F = F * self.on
        d.xfrc_applied[b, :3] = self.F
        d.xfrc_applied[b, 3:] = (4 * e - 0.15 * v[:3]) * self.on
        self.peak = max(self.peak, abs(self.F[0]), abs(self.F[1]))


class Taker:
    """Runs at 100 Hz. spot: the box in the robot's level axle frame (ahead, left, above the floor), from the camera."""

    def __init__(self, bal):
        self.b, self.step, self.t0, self.ok, self.sq = bal, "wait", 0.0, 0.0, bal.m.actuator("squeeze").id

    def go(self, s, t):
        self.step, self.t0, self.ok = s, t, 0.0

    def tick(self, t, spot, v=0.0):
        b, s, age, w = self.b, self.step, t - self.t0, 0.0
        rise = b.fb.arm - b.pitch - UP
        held = lambda c, T: (setattr(self, "ok", self.ok + DT if c else 0.0), self.ok > T)[1]
        if s == "wait":  # roll up to the box so that it sits between the pads
            th = b.rest_level(UP)
            ex = spot[0] - LEG * math.sin(th) - REACH * math.cos(UP)
            ez = spot[2] - R - LEG * math.cos(th) - REACH * math.sin(UP)
            v = float(np.clip(0.8 * ex, -0.1, 0.1)) if abs(ex) < 0.25 else 0.0
            w = (
                float(np.clip(2 * math.atan2(spot[1], spot[0]), -0.3, 0.3))
                if abs(ex) < 0.25 and abs(spot[1]) > 0.006
                else 0.0
            )  # turn to face it
            if held(abs(ex) < 0.012 and abs(ez) < 0.03 and abs(spot[1]) < 0.015 and abs(b.speed) < 0.04, 0.5):
                self.go("grip", t)
        elif s == "grip":
            if age > 0.8:
                self.go("take", t)
        elif s == "take":  # offer lift until the arm rises 2 deg, 11 mm: 1 deg is no more than the hand trembles
            if rise < math.radians(2):
                b.load += 0.5 * DT
            if held(rise > math.radians(2), 0.2) or b.load > 1.6:
                self.go("have", t)
        elif (
            s == "have"
        ):  # first hold still, or robot and person trade the weight for ever. Then the person has let go: what the spring still holds up is the error of the weight
            if age > 1.5:
                b.load = float(np.clip(b.load - 0.8 * SOFT * rise / (9.81 * REACH * math.cos(UP)) * DT, 0, 2))
        elif s == "offer":  # standing still for the person to take it: a lift of 2 deg means "mine"
            if held(rise > math.radians(2), 0.25):
                self.go("hold", t)
        elif s == "hold":  # keep hold while the person gets a proper grip; hands gone again: keep the box
            if held(rise < math.radians(0.7), 0.5):
                self.go("offer", t)
            elif age > HOLD:
                self.go("give", t)
                self.w0 = b.load
        elif s == "give":
            b.load = max(0.0, b.load - self.w0 * DT / 1.5)
            if b.load == 0:
                self.go("open", t)
        shut = s in ("grip", "take", "have", "offer", "hold", "give")
        b.d.ctrl[self.sq] = GRIP if shut else 0.0
        b.step(
            v,
            w,
            arm=UP,
            level=True,
            soft=SOFT if s in ("grip", "take", "have", "offer", "hold", "give", "open") else None,
        )


def trial(seed, pitch=0.0, roll=0.0, frame=None):
    import robot

    rng = np.random.default_rng(seed)
    s = robot.load(os.path.join(HERE, "zing.xml"))
    s.delete(s.body("box"))
    parcel(s.worldbody, "parcel", 0.6, 0, 0.8)
    m = s.compile()
    d = mujoco.MjData(m)
    kg = rng.uniform(0.3, 1.2)
    B = m.body("parcel").id
    m.body_inertia[B] *= kg / m.body_mass[B]
    m.body_mass[B] = kg
    b = Balance(m, d, "", rng.normal(0, 0.003), rng)
    T, eye = Taker(b), Eye(rng)
    b.load = 0.0
    th = b.rest_level(UP)
    d.qpos[:7] = [0, 0, R + LEG * math.cos(th), math.cos(th / 2), 0, math.sin(th / 2), 0]
    d.qpos[b.jq] = UP + th
    P, Q = math.radians(rng.uniform(-pitch, pitch)), math.radians(rng.uniform(-roll, roll))
    qp, qr, q = np.zeros(4), np.zeros(4), np.zeros(4)
    mujoco.mju_axisAngle2Quat(qp, [0, 1, 0], P)
    mujoco.mju_axisAngle2Quat(qr, [1, 0, 0], Q)
    mujoco.mju_mulQuat(q, qp, qr)
    a = m.joint(m.body_jntadr[B]).qposadr[0]
    off = rng.uniform(-0.008, 0.008, 3)
    react = rng.uniform(0.3, 1.5)
    spot = np.array([LEG * math.sin(th) + REACH * math.cos(UP), 0, R + LEG * math.cos(th) + REACH * math.sin(UP)]) + off
    far = spot + [0.30, 0, 0.10]
    d.qpos[a : a + 3], d.qpos[a + 3 : a + 7] = far, q
    mujoco.mj_forward(m, d)
    b.sense()
    H = Hand(m, d, "parcel")
    H.goal, H.q = far.copy(), q
    box = d.body("parcel")
    i, phase, tp, changed, again = 0, "bring", 0.0, False, 0.0
    name = f"{kg:.2f} kg, tilt {math.degrees(P):+.0f}/{math.degrees(Q):+.0f} deg"
    while d.time < 60:
        t = d.time
        if i % 5 == 0:
            sp = eye.see(b, *box.xpos[:2], 0)
            v = 0.0
            if phase == "bring":
                H.goal = H.goal + np.clip(spot - H.goal, -0.15 * DT, 0.15 * DT)
            if phase == "bring" and T.step == "have" and t - T.t0 > react:
                H.letgo = True
                phase, tp = "robot", t
            if phase == "robot":  # it has the box alone: drive back a bit, stop, offer it
                v = -0.2 if 3 < t - tp < 5.5 else 0.0
                if t - tp > 8:
                    T.go("offer", t)
                    est = b.load
                    phase, tp = "ask", t
                    H.goal, H.q, H.letgo, H.carry, H.on = box.xpos.copy(), box.xquat.copy(), False, 0.0, 0.0
            if phase == "ask":
                shy = seed % 3 == 0 and not changed  # every third person changes their mind once
                if T.step == "offer" and t - tp > 1:
                    H.goal[2] += 0.03 * DT
                if shy and T.step == "hold" and t - T.t0 > 2:
                    H.letgo = changed = True
                    again = t + 3
                if changed and H.letgo and t > again:
                    assert T.step == "offer", "let go of the box with nobody holding it"
                    H.letgo, H.carry, H.goal, tp = False, 0.0, box.xpos.copy(), t
                if T.step == "open" and t - T.t0 > 1:
                    phase, tp = "away", t
                    end = H.goal + [0.35, 0, 0.12]
            if phase == "away":
                H.goal = H.goal + np.clip(end - H.goal, -0.25 * DT, 0.25 * DT)
            if phase == "away" and t - tp > 3:
                ok = box.xpos[2] > 0.6 and np.linalg.norm(box.xpos[:2] - d.xpos[b.b][:2]) > 0.3
                return (
                    bool(ok),
                    f"{name}: felt {est:.2f} kg, sideways push on the hand up to {H.peak:.0f} N, {t:.0f} s"
                    + ("" if ok else "  BOX LOST"),
                    abs(est - kg),
                    H.peak,
                )
            T.tick(t, (sp[0], sp[1], box.xpos[2] + rng.normal(0, 0.002)), v)
        if phase == "robot" and H.on == 0:
            d.xfrc_applied[B] = 0
        else:
            H.push(t, m.opt.timestep)
        if frame:
            frame(m, d, T, H, phase)
        mujoco.mj_step(m, d)
        i += 1
        if d.xmat[b.b][8] < 0.5:
            return False, f"{name}: fell in {T.step}", 9, H.peak
        if box.xpos[2] < 0.25:
            return False, f"{name}: box dropped in {T.step}", 9, H.peak
    return False, f"{name}: out of time in {T.step} / {phase}", 9, H.peak


def one(a):
    return trial(*a)


if __name__ == "__main__":
    n = int(sys.argv[1]) if len(sys.argv) > 1 else 1
    tl = [float(x) for x in sys.argv[2:4]] or [0, 0]
    from concurrent.futures import ProcessPoolExecutor

    with ProcessPoolExecutor(5) as ex:
        rs = list(ex.map(one, [(k, *tl) for k in range(n)]))
    for k, x in enumerate(rs):
        print("" if x[0] else f"seed {k}: {x[1]}\n", end="")
    ok = [x for x in rs if x[0]]
    print(
        f"{len(ok)}/{n} taken and given back, tilt up to {tl}; e.g. {(ok or rs)[0][1]}"
        + (
            f"; weight error up to {max(x[2] for x in ok):.2f} kg, hand pushed up to {max(x[3] for x in ok):.0f} N"
            if ok
            else ""
        )
    )
    sys.exit(int(len(ok) < 0.95 * n))
