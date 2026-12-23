"""Rest: with no task Zing sits down on its arm tips and switches its motors off. Same for Ming.

Down: arms 10 deg ahead of vertical, roll back slowly, lean forward until the tips touch (felt as load on the arm servo), brake, turn the
wheels into an X. Then nothing can roll and the pose holds itself: wheel and arm motors off. Without the X it would slide flat.
Up: wheels straight, crouch a little while rolling back, then the arms push off and swing behind. The wheels follow 0.13 s later and drive
under the body. The order matters: at 1 m/s the wheel motors have 0.4 of their 2 Nm left, so they can't do it without the push.

    python3 sim/rest.py        40 times down and up: weight +-5 %, grip 0.6 to 1, slope up to 1.5 deg either way, sensor noise
"""

import math, os
import numpy as np
from control import DT, LEG, R

SKID, AHEAD, CROSS = (
    0.010,
    math.radians(10),
    0.6,
)  # tip radius (sim/zing.xml), arms ahead of vertical, wheel angle in the X
CROUCH, SWEEP, BACK = (
    math.radians(17),
    2.8,
    math.radians(95),
)  # getting up: arms ahead before the push, push speed in rad/s, arms behind vertical after it
SPACE = 1.2  # m that must be free ahead and behind


class Rest:
    """start("down") or start("up"), then tick(t) at 100 Hz instead of Balance.step until job is None. asleep: motors are off."""

    def __init__(self, bal, pre=""):
        self.b, m = bal, bal.m
        self.steer = [m.actuator(f"{pre}steer_{s}").id for s in "LR"]
        self.job, self.asleep, self.arm = None, False, -math.pi / 2
        self.lean = math.acos(
            (m.geom(pre + "skid_L").pos[0] * math.cos(AHEAD) + SKID - R) / LEG
        )  # body lean with wheels and tips on the floor: Zing 30 deg

    def start(self, job, t):
        self.job, self.step, self.t0 = job, "arms" if job == "down" else "straight", t
        self.asleep = False
        self.arm = self.b.fb.arm - self.b.pitch

    def go(self, n, t):
        self.step, self.t0 = n, t

    def wheels(self, v):
        [
            self.b.torque(i, np.clip(15 * (v - self.b.speed), -2, 2)) for i in (0, 1)
        ]  # speed hold, only right while the tips carry

    def swing(self, goal, rate):
        """Arms towards goal at rate, rad/s. Returns the lead the servo needs to keep up; without it, it brakes."""
        step = np.clip(goal - self.arm, -rate * DT, rate * DT)
        self.arm += step
        return self.b.kv / self.b.m.actuator_gainprm[self.b.asw, 0] * (step / DT + self.b.smooth[4])

    def cross(self, k):
        self.b.d.ctrl[self.steer] = [k * CROSS, -k * CROSS]

    def tick(self, t):
        b, s, age, d = self.b, self.step, t - self.t0, self.b.d
        if s == "arms":
            goal = AHEAD - math.pi / 2
            self.arm += np.clip(goal - self.arm, -0.8 * DT, 0.8 * DT)
            near = abs(goal - self.arm) < 0.01
            b.step(-0.3 if near else 0, 0, arm=self.arm)
            if not near:
                self.t0 = t
            elif age > 1.2:
                self.go("lean", t)
                self.ref = b.pitch
            return
        if s == "balance":
            self.up |= b.pitch < math.radians(11)
            lead = self.swing(-math.pi / 2, 0.8) if self.up else self.swing(-math.pi / 2 - BACK, SWEEP)
            b.step(0, 0, arm=self.arm)
            d.ctrl[b.asw] += lead  # behind: their weight helps the body back
            if age > 3 and abs(self.arm + math.pi / 2) < 0.01 and abs(b.speed) < 0.05:
                self.job = None
            return
        rate = b.sense()
        if s in ("brake", "cross", "straight"):
            d.ctrl[b.asw] = self.hold  # the joint, not the arm's angle to the floor: that would sink along with the hip
        if s == "lean":  # follow a smooth lean over 0.8 s; the arms give a little when they land
            k = min(age / 0.8, 1)
            D = self.lean - self.ref
            q = b.fb.arm
            my, cy = b.arm()
            a = q - b.pitch
            u = 15 * (b.pitch - self.ref - D * k * k * (3 - 2 * k)) + 2 * (rate - D * 6 * k * (1 - k) / 0.8)
            [b.torque(i, u) for i in (0, 1)]
            d.ctrl[b.asw] = (
                q
                + (
                    20 * (self.arm + b.pitch - q)
                    + 9.81 * my * (cy[0] * math.cos(a) - cy[2] * math.sin(a))
                    + (b.kv - 3) * b.fb.arm_rate
                )
                / b.m.actuator_gainprm[b.asw, 0]
            )
            if age > 0.2 and abs(b.fb.arm_load) > 1:
                self.hold = self.arm + self.lean
                self.go("brake", t)
        elif s == "brake":
            self.wheels(0)
            self.go("cross", t) if age > 1 else None
        elif s == "cross":
            self.wheels(0)
            self.cross(min(age / 0.6, 1))
            if age > 1.2:
                self.go("off", t)
        elif s == "off":
            d.ctrl[b.aw] = 0
            b.m.actuator_gainprm[b.asw, 0] = b.m.actuator_biasprm[b.asw, 1] = b.m.actuator_biasprm[b.asw, 2] = 0
            self.job, self.asleep = None, True
        elif s == "straight":
            b.m.actuator_gainprm[b.asw, 0], b.m.actuator_biasprm[b.asw, 1], b.m.actuator_biasprm[b.asw, 2] = (
                300,
                -300,
                -b.kv,
            )
            self.wheels(0)
            self.cross(1 - min(age / 0.6, 1))  # zing.xml's arm servo, on again
            if age > 1:
                self.go("run", t)
        elif s == "run":
            self.wheels(-min(age, 0.45))
            lead = self.swing(-math.pi / 2 - BACK, SWEEP) if age > 0.47 else self.swing(-math.pi / 2 + CROUCH, 0.7)
            d.ctrl[b.asw] = self.arm + b.pitch + lead
            if age > 0.6:
                self.go("balance", t)
                self.up = False
                b.reset()


def trial(seed, frame=None):
    import mujoco, robot
    from control import Balance

    rng = np.random.default_rng(seed)
    s = robot.load(os.path.join(os.path.dirname(os.path.abspath(__file__)), "zing.xml"))
    s.delete(s.body("box"))
    m = s.compile()
    k = rng.uniform(0.95, 1.05)
    m.body_mass *= k
    m.body_inertia *= k
    m.geom_friction[:, 0] *= rng.uniform(0.6, 1)
    tilt = math.radians(rng.uniform(-1.5, 1.5))
    m.opt.gravity[:] = [-9.81 * math.sin(tilt), 0, -9.81 * math.cos(tilt)]
    d = mujoco.MjData(m)
    b = Balance(m, d, "", math.radians(0.3) * rng.normal(), rng)
    r = Rest(b)
    th = b.rest(-math.pi / 2)
    d.qpos[:7] = [0, 0, R + LEG * math.cos(th), math.cos(th / 2), 0, math.sin(th / 2), 0]
    d.qpos[b.jq] = -math.pi / 2
    mujoco.mj_forward(m, d)
    b.sense()
    x = lambda: float(d.body("wheel_L").xpos[0])
    out = dict(seed=seed, ok=False, stand=[], sunk=0.0, steer=0.0, top=0.0)
    path = [[], []]
    done = 0
    touch = set()
    woke = z = 0.0
    for n in range(int(40 / m.opt.timestep)):
        t = d.time
        if n % 5 == 0:
            if r.job:
                r.tick(t)
                path[r.job == "up"].append(x())
                out["top"] = max(out["top"], abs(b.speed))
            elif r.asleep:
                b.sense()
                out["steer"] = max(out["steer"], *(abs(float(d.actuator(a).force[0])) for a in r.steer))
                touch |= {
                    m.geom(g).name or m.body(m.geom_bodyid[g]).name
                    for c in d.contact[: d.ncon]
                    for g in (c.geom1, c.geom2)
                } - {"floor"}
                if t - woke > 8:
                    out["sunk"] = 1000 * (z - d.body("base").xpos[2])
                    r.start("up", t)
                    done = 1
            else:
                b.step(0, 0, arm=-math.pi / 2)
                if t > 1 and not done:
                    out["stand"].append(np.abs(d.ctrl[b.aw]).mean())
                if t > 3 and not done:
                    r.start("down", t)
                    done = 0.5
                if done == 1:
                    done = t
                if done > 1 and t - done > 2:
                    out["ok"] = abs(b.speed) < 0.1
                    break
            if r.job:
                woke, z = t, d.body("base").xpos[2]
        if frame:
            frame(m, d)
        mujoco.mj_step(m, d)
        if d.body("base").xpos[2] < 0.28:
            out["fell"] = f"{r.job} {r.step}"
            break
    out["sat"] = done > 0.5
    out["room"] = [round(max(abs(v - p[0]) for v in p), 2) if p else 0 for p in path]
    out["touch"] = sorted(touch)
    out["stand"] = float(np.mean(out["stand"]))
    out["time"] = round(d.time, 1)
    return out


if __name__ == "__main__":
    from concurrent.futures import ProcessPoolExecutor

    with ProcessPoolExecutor(5) as ex:
        rs = list(ex.map(trial, range(40)))
    w = lambda k: max(r[k] for r in rs)
    up = [r for r in rs if r["ok"]]
    sat = [r for r in rs if r["sat"]]
    print(
        f"{len(sat)}/{len(rs)} sat down and rested 8 s with wheel and arm motors off, sank at most {w('sunk'):.1f} mm; steering gears hold {w('steer'):.2f} Nm\n{len(up)}/{len(rs)} stood up again; top speed {w('top'):.2f} m/s; room used, down/up, m: usual {np.median([r['room'] for r in rs], 0)}, most {np.max([r['room'] for r in rs], 0)}"
    )
    assert len(sat) == len(up) == len(rs) and w("sunk") < 3
