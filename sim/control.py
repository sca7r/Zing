"""Hand-tuned balance and drive controller for Zing/Ming, 100 Hz. Uses only what the robot measures: IMU, wheel speeds, arm angle.
Gains from rl/test_mdp.py. An RL policy can replace step() later; its inputs and outputs are the same."""

import os
import mujoco, numpy as np
from feedback import Feedback
from robot import TYRE as R, arm_motor  # wheel radius: the DDSM115's own rubber tyre, 100.7 mm across

LEG, HALF, STALL, W_FREE, DT = (
    0.37,
    0.1975,
    2.0,
    200 * 22.2 / 18 * 2 * np.pi / 60,
    0.01,
)  # 200 rpm at 18 V, here on 6 cells (22.2 V nominal, never charged above 24 V)
V_MAX = 0.6  # m/s: at 0.5 it recovers from a 16 deg lean, at 0.8 from 7, at 1.0 from none (check_lean.py)


def lean_limit(v, mass, grip=1.0):
    """Lean from the rest pose, rad, that full power can still hold at speed v: tan(lean) = a / g. Beyond it a fall is certain.
    a is whatever is smaller: motor force / mass (torque drops to zero at top speed) or tyre grip."""
    return np.arctan(min(2 * STALL * max(0.0, 1 - abs(v) / R / W_FREE) / R / mass, grip * 9.81) / 9.81)


class Balance:
    SOFT_KV = 1.0  # Nm s/rad of arm damping left when soft. The servo's full 6 passes every rock on to the partner: 17/25 docked, with 1 25/25
    SMOOTH = float(os.environ.get("SMOOTH", 0.5))  # low-pass on every reading: 1 = off. Lower = calmer but later

    def __init__(self, m, d, pre="", tilt_bias=0.0, rng=None, **rates):
        self.m, self.d, self.bias = m, d, tilt_bias
        self.reset()  # tilt_bias: IMU error, rad
        self.fb = Feedback(m, d, pre, rng, **rates)  # everything below reads this, never the simulator
        self.smooth = None
        self.kv = -m.actuator_biasprm[m.actuator(pre + "swing").id, 2]
        self.load = 0.0  # kg held between the pads, 0.32 m out: set it while lifting, so the lean changes with the weight and not after it
        self.jw = [m.joint(f"{pre}wheel_{s}").dofadr[0] for s in "LR"]
        self.aw = [m.actuator(f"{pre}wheel_{s}").id for s in "LR"]
        self.b, self.dof = m.body(pre + "base").id, m.joint(pre + "root").dofadr[0]
        sw = m.joint(pre + "swing")
        self.jq, self.asw = sw.qposadr[0], m.actuator(pre + "swing").id
        yk = m.body(pre + "yoke").id
        kids = [yk] + [i for i in range(m.nbody) if m.body_parentid[i] == yk]
        fix = [self.b] + [
            i
            for i in range(m.nbody)
            if m.body_parentid[i] == self.b
            and i != yk
            and i not in m.jnt_bodyid[[m.joint(f"{pre}wheel_{s}").id for s in "LR"]]
        ]  # body, steering, sensors
        self.mb = m.body_mass[fix].sum()
        self.cb = sum(m.body_mass[i] * (m.body_ipos[i] + (m.body_pos[i] if i != self.b else 0)) for i in fix) / self.mb
        self.my = m.body_mass[kids].sum()
        self.cy = sum(m.body_mass[i] * (m.body_ipos[i] + (m.body_pos[i] if i != yk else 0)) for i in kids) / self.my

    def reset(self):
        self.v = self.w = self.turn = self.own = 0.0
        self.hill = np.zeros(2)

    def hold(self, q):
        """The steady push that keeps the robot in place, learned from its speed error. Two causes, told apart by the motors, which have to push all the time on a slope and not at all against a wrong tilt reading:
        hill (forward, left) belongs to the floor, so it turns the other way when the robot turns; own belongs to the robot. All in one, a turn on a 4.7 deg ramp drifted 47 cm and off its edge."""
        t = self.yaw_rate * DT
        x, y = self.hill
        x, y = x + y * t + (self.speed - self.v) * DT, y - x * t
        c, s = np.cos(q), np.sin(q)
        my, cy = self.arm()
        high = np.hypot(
            self.mb * self.cb[0] + my * (c * cy[0] - s * cy[2]),
            self.mb * self.cb[2] + my * (s * cy[0] + c * cy[2]) + (self.mb + my) * LEG,
        )  # mass x height above the axle
        part = 0.004 * (
            (1 - 30 / (9.81 * high)) / 1.5 * self.fb.last.mean() * STALL - x
        )  # on a slope it also has to lean: hence not simply the push / 1.5. 30 and 1.5: gains in step()
        self.hill = np.clip([x + part, y], -0.6, 0.6)
        self.own = np.clip(self.own - part, -0.6, 0.6)
        return np.clip(self.hill[0] + self.own, -0.6, 0.6)  # enough torque for a 10 deg slope

    def arm(self):
        """Mass and centre of everything that swings, box included."""
        M = self.my + self.load
        return M, (self.my * self.cy + self.load * np.array([0.32, 0, 0])) / M

    def rest(self, q):
        """Body pitch that puts the centre of mass over the axle, arm at angle q."""
        c, s = np.cos(q), np.sin(q)
        my, cy = self.arm()
        x = self.mb * self.cb[0] + my * (c * cy[0] - s * cy[2])
        z = self.mb * self.cb[2] + my * (s * cy[0] + c * cy[2])
        return -np.arctan2(x, z + (self.mb + my) * LEG)

    def rest_level(self, up=0.0):
        """Body pitch when balancing with the arm level, or at angle up above the horizon."""
        th = 0.0
        for _ in range(50):
            th = self.rest(th + up)
        return th

    def sense(self):
        arm_motor(self.m, self.d, self.asw, self.fb.va[0])
        self.fb.update()
        new = np.r_[self.fb.g, self.fb.gyro, self.fb.wheel.mean()]
        self.smooth = new if self.smooth is None else self.smooth + self.SMOOTH * (new - self.smooth)
        g, w, wheel = self.smooth[:3], self.smooth[3:6], self.smooth[6]
        self.pitch, self.roll = np.arctan2(g[0], -g[2]) + self.bias, np.arctan2(-g[1], -g[2])
        self.speed = (wheel + w[1]) * R
        self.yaw_rate = w @ -g
        return w[1]

    def torque(self, i, u):
        qd = self.d.qvel[self.jw[i]]
        self.fb.last[i] = u / STALL
        self.d.ctrl[self.aw[i]] = np.clip(
            u, max(-STALL, -STALL * (1 + qd / W_FREE)), min(STALL, STALL * (1 - qd / W_FREE))
        )

    def step(self, v, w, arm=0.0, level=True, soft=None):
        """v m/s, w rad/s; arm: angle above the horizon if level, else relative to the body.
        soft: arm spring in Nm/rad on top of carrying its own weight, for when something else holds the arm (docking). None = stiff."""
        rate = self.sense()
        q = self.fb.arm
        self.fb.cmd[:] = v, w, arm, arm
        th = self.rest(q)
        goal = arm + self.pitch * level
        if soft is not None:
            my, cy = self.arm()
            goal = (
                q
                + (
                    soft * (goal - q)
                    + 9.81 * my * (cy[0] * np.cos(q - self.pitch) - cy[2] * np.sin(q - self.pitch))
                    + (self.kv - self.SOFT_KV) * self.fb.arm_rate
                )
                / self.m.actuator_gainprm[self.asw, 0]
            )
        self.d.ctrl[self.asw] = goal
        v = np.clip(v, -V_MAX, V_MAX)
        self.v += np.clip(v - self.v, -0.008, 0.008)
        self.w += np.clip(w - self.w, -0.02, 0.02)
        u = (self.pitch - th) * 15 + rate * 2 + (self.speed - self.v) * 3 + self.hold(q) * 1.5
        self.turn = np.clip(self.turn + (self.yaw_rate - self.w) * DT, -0.2, 0.2)
        s = 1.5 * (self.yaw_rate - self.w) + 5 * self.turn  # turn: heading error, or slow turns stall on tyre friction
        self.torque(0, u + s)
        self.torque(1, u - s)


if __name__ == "__main__":
    # one turn on the spot: on a 4.7 deg ramp, and on the flat with a tilt sensor 1 deg wrong. The robot must stay where it is
    import mujoco, robot

    for slope, wrong, most in ((4.7, 0, 0.20), (0, 1, 0.05)):
        s = robot.load(os.path.join(os.path.dirname(os.path.abspath(__file__)), "zing.xml"))
        s.delete(s.body("box"))
        m = s.compile()
        a = np.radians(slope)
        m.opt.gravity[:] = -9.81 * np.sin(a), 0, -9.81 * np.cos(a)  # leaning gravity = a ramp
        d = mujoco.MjData(m)
        b = Balance(m, d, "", np.radians(wrong))
        q = -np.pi / 2
        th = b.rest(q) - a
        d.qpos[:7] = 0, 0, R + LEG * np.cos(th), np.cos(th / 2), 0, np.sin(th / 2), 0
        d.qpos[b.jq] = q
        mujoco.mj_forward(m, d)
        f = b.fb
        plain = f.update
        at = []

        def update():
            plain()
            f.g = d.xmat[b.b].reshape(3, 3).T @ (m.opt.gravity / 9.81) + f.rng.normal(
                0, 0.004, 3
            )  # the IMU feels the leaning gravity

        f.update = update
        for n in range(int(21.6 / m.opt.timestep)):
            if n % round(DT / m.opt.timestep) == 0:
                b.step(0, 0.5 if 6 <= d.time < 18.6 else 0, arm=q, level=False)
            mujoco.mj_step(m, d)
            if d.time >= 6:
                at.append((d.xpos[b.b] - d.xmat[b.b].reshape(3, 3)[:, 2] * LEG)[:2])
        far = np.hypot(*(np.array(at) - at[0]).T).max()
        print(f"turn on a {slope} deg slope, tilt sensor {wrong} deg wrong: moved {100 * far:.0f} cm at most")
        assert far < most and d.xmat[b.b][8] > 0.9
