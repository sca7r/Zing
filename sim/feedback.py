"""What the robot knows about itself: the only place the controllers read sensors. IMU, wheel motors and servos at 100 Hz.

Between two motor readings the last one is kept, as on the real bus. frame() is the observation the RL policy uses (order of rl/mdp.py), and
save() writes the log that RL needs later to match the simulated motors to the real ones.
    python3 sim/feedback.py      self-check
"""

import mujoco, numpy as np, robot

IMU_HZ, MOTOR_HZ, DT = 100, 100, 0.01  # motors: 100 for the hand-tuned controller; the RL policy will be trained for 50
# one sigma or step size, ASSUMED until measured on the real parts. rl/mdp.py trains with more noise on purpose. Gyro: a BMI088 has 0.014 deg/s/rtHz = 0.002 rad/s here; 5 x that for vibration
GYRO, GRAVITY, WHEEL, ENCODER, RATE, LOAD, TOF = (
    0.01,
    0.004,
    0.15,
    2 * np.pi / 4096,
    0.05,
    0.01,
    0.005,
)  # rad/s, -, rad/s, rad per step (ST3215: 12 bit), rad/s, share of stall torque per step, m


class Feedback:
    def __init__(self, m, d, pre="", rng=None, motor_hz=MOTOR_HZ, imu_hz=IMU_HZ):
        self.d, self.rng, self.skip, self.skip_imu, self.n = (
            d,
            rng or np.random.default_rng(0),
            round(1 / DT / motor_hz),
            round(1 / DT / imu_hz),
            0,
        )
        J = lambda n: m.joint(pre + n)
        self.b, self.dof = m.body(pre + "base").id, J("root").dofadr[0]
        self.jw = [J(f"wheel_{s}").dofadr[0] for s in "LR"]
        self.aw = [m.actuator(f"{pre}wheel_{s}").id for s in "LR"]
        st = (
            [f"steer_{s}" for s in "LR"]
            if m.nu and any(m.actuator(i).name == pre + "steer_L" for i in range(m.nu))
            else []
        )
        self.servo = ["swing", "slide_L"] + st
        self.act = [m.actuator(pre + {"slide_L": "squeeze"}.get(n, n)).id for n in self.servo]
        self.qa, self.va = [J(n).qposadr[0] for n in self.servo], [J(n).dofadr[0] for n in self.servo]
        self.stall = np.array([m.actuator_forcerange[a, 1] for a in self.act])
        self.stall[0] = robot.ARM_STALL
        self.step = np.array([ENCODER, ENCODER * 0.0108] + [ENCODER] * len(st))  # pads: a 10.8 mm pinion on the servo
        self.calm = np.zeros(2)
        self.cmd, self.last, self.log = np.zeros(4), np.zeros(2), None
        self.gyro, self.g = np.zeros(3), np.array([0, 0, -1.0])
        self.tof_id = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_SENSOR, pre + "tof_front")
        self.tof_at = m.sensor_adr[self.tof_id]
        assert self.tof_id >= 0

    def update(self):
        """Call once per control step (100 Hz)."""
        d, r = self.d, self.rng
        if self.n % self.skip_imu == 0:
            self.gyro = d.qvel[self.dof + 3 : self.dof + 6] + r.normal(0, GYRO, 3)
            self.g = -d.xmat[self.b].reshape(3, 3)[2] + r.normal(0, GRAVITY, 3)
        if self.n % self.skip == 0:
            self.wheel = d.qvel[self.jw] + r.normal(0, WHEEL, 2)
            self.calm += 0.2 * (
                self.wheel - self.calm
            )  # calm: smoothed over 50 ms, for joined driving; too late for balancing
            self.current = d.actuator_force[self.aw].copy()
            self.pos = np.round(d.qpos[self.qa] / self.step) * self.step
            self.rate = d.qvel[self.va] + r.normal(0, RATE, len(self.va)) * [1, 0.0108, 1, 1][: len(self.va)]
            self.load = np.round(d.actuator_force[self.act] / self.stall / LOAD) * LOAD * self.stall
        self.n += 1
        if self.log is not None:
            self.log.append(np.r_[d.time, self.frame(), self.current, self.load])

    @property
    def tof(self):
        z = self.d.sensordata[self.tof_at]
        return (
            z + self.rng.normal(0, TOF) if z >= 0 else np.inf
        )  # distance sensor between the arms, looking along them, m

    arm = property(lambda s: s.pos[0])
    arm_rate = property(lambda s: s.rate[0])
    arm_load = property(lambda s: s.load[0])
    pad = property(lambda s: 0.070 - s.pos[1])
    steer = property(lambda s: s.pos[2:])
    steer_rate = property(lambda s: s.rate[2:])

    def frame(self):
        """gyro 3 | gravity 3 | speed, turn, arm goal 3 | arm target now 1 | arm angle 1 | arm rate 1 | wheel speed 2 | last action 2. Real units; multiply by mdp.SCALE for the policy."""
        return np.r_[self.gyro, self.g, self.cmd, self.arm, self.arm_rate, self.wheel, self.last]

    def save(self, path):
        np.savez_compressed(
            path, log=np.array(self.log), columns="time, frame 16, wheel torque 2, servo torque " + " ".join(self.servo)
        )


if __name__ == "__main__":
    import os, re

    H = os.path.dirname(os.path.abspath(__file__))
    m = robot.load(os.path.join(H, "zing.xml")).compile()
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    f = Feedback(m, d, motor_hz=50)
    seen, imu = [], []
    for _ in range(100):
        d.qvel[f.jw] += 0.1
        f.update()
        seen.append(f.wheel[0])
        imu.append(f.gyro[0])
    assert len(set(seen)) == 50 and len(set(imu)) == 100, "rates"
    src = open(os.path.join(H, "..", "rl", "mdp.py")).read()
    assert len(f.frame()) == int(re.search(r"^FRAME = (\d+)", src, re.M)[1])
    assert float(re.search(r"WHEEL_R, HALF_TRACK = 0.370, ([\d.]+)", src)[1]) == robot.TYRE, "wheel radius in rl/mdp.py"
    print("motors 50 readings/s, IMU 100/s, frame matches rl/mdp.py:", len(f.frame()), "values")
