"""Pick a box off a stand and put it down on another one, balancing on two wheels the whole time. Nothing is glued: the pads grip by friction.

    python3 sim/pick.py [N]      N random trials: pick, drive back, box overhead, come back, put it down

The stand carries the docking tags on its front, so the robot measures it the way it measures Ming (../mingle/sim/check_tag.py).
The box itself is found with the depth camera, before the arms come up, so it may stand up to 3 cm off centre and 10 deg turned.
Finding: the pads open to 140 mm, so a box has to be narrower than that to drive the arms round it. 100 mm leaves 20 mm a side.
"""

import math, os, sys

os.environ.setdefault("OMP_NUM_THREADS", "1")
os.environ.setdefault("MUJOCO_GL", "egl")
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path += [HERE, os.path.join(HERE, "..", ".venv", "lib", f"python3.{sys.version_info[1]}", "site-packages")]
import mujoco, numpy as np
from control import DT, LEG, R, Balance
from robot import CAM, CAM_YAW, FOV, NOISE, cam_axes

REACH, TOP, BOX, KG = (
    0.32,
    0.350,
    (0.06, 0.05, 0.07),
    1.5,
)  # pads from the hip; stand top; box half sizes, m; kg (the owner's maximum)
STOW, FAR, NEAR = (
    -math.pi / 2,
    0.85,
    0.012,
)  # arms down; distance (axle to box) where the arms may swing; how close counts as there
SOFT = 20.0  # Nm/rad of arm spring while a stand carries the box too
HOLDK = 1.5  # 1/s: how hard position is corrected while lowering
HOVER = 0.025  # m above the stand: here the box waits until it is over its spot. On a long drive it slides in the grip and hangs up to 12 mm
# lower; at 8 mm it stood on the stand already, could not be moved any more, and after five tries the robot gave up
GATE = 0.20  # pads this far from the box centre: last point where the robot may still turn freely
BOX_AT = 0.18  # m: the distance sensor between the arms reads 0.13 with a box in the grip, 0.29 and more without. The cameras are blind closer than 0.3 m
GRIP = (
    0.070 - BOX[1] + 0.010
)  # slide travel: 10 mm past the surface = about 15 N per pad with the 3 N/mm servo loop; 1 kg slips below 5 N


class Handler:
    """Give it the spot (x, y, yaw of the stand in the robot's level axle frame) at 100 Hz; it moves the robot until job is None again."""

    def __init__(self, bal, pre="", cam=None):
        self.b, self.sq, self.job, self.arm, self.t0, self.ok, self.sure, self.why = (
            bal,
            bal.m.actuator(pre + "squeeze").id,
            None,
            STOW,
            0.0,
            0.0,
            False,
            "",
        )
        self.held, self.cam, self.off, self.pics = (
            0.0,
            cam,
            np.zeros(3),
            [],
        )  # cam: depth camera (Depth). Without one the box is taken to be at the centre of the stand

    def start(self, job, t):
        self.job, self.step, self.t0, self.tries, self.why, self.up = (
            job,
            "look" if job == "pick" and self.cam else "swing",
            t,
            0,
            "",
            0.0 if job == "pick" else 0.035,
        )
        self.off, self.pics = np.zeros(3), []

    def pad(self, up):
        return LEG * math.sin(self.b.rest_level(up)) + REACH * math.cos(up)  # how far ahead of the axle the pads are

    def pads(self):
        b = self.b
        return LEG * math.sin(b.pitch) + REACH * math.cos(
            b.fb.arm - b.pitch
        )  # the same from the measured lean and arm: where they really are, also while rocking

    def lift(self, above):
        """Arm angle that puts the box's bottom this far above the stand."""
        up = 0.0
        for _ in range(10):
            up = math.asin(np.clip((TOP + BOX[2] + above - R - LEG * math.cos(self.b.rest_level(up))) / REACH, -1, 1))
        return up

    def tick(self, t, spot):
        b, pick, s, v, w, goal, rate = self.b, self.job == "pick", self.step, 0.0, 0.0, self.arm, 1.0
        go = lambda n: (setattr(self, "step", n), setattr(self, "t0", t), setattr(self, "ok", 0.0))
        age = t - self.t0
        ahead, side, turn = spot
        ox, oy, oa = self.off
        c, n = math.cos(turn), math.sin(turn)
        ahead, side, turn = (
            ahead + c * ox - n * oy,
            side + n * ox + c * oy,
            turn + oa,
        )  # aim for the box, wherever it is on the stand
        self.bearing = math.atan2(side, ahead)
        travel = self.lift(0.0 if pick else 0.035)
        aim = 0.0 if pick else self.held  # the box, not the pads, has to end up over the spot

        def line(stop, pads=None):  # follow the stand's centre line up to stop (pads to box)
            e = ahead * math.cos(turn) + side * math.sin(turn) - (self.pad(self.arm) if pads is None else pads) - stop
            off = -ahead * math.sin(turn) + side * math.cos(turn)  # off: how far left of me the line is
            return (
                float(np.clip(0.8 * e, -0.15, 0.15)),
                float(np.clip(2.0 * (turn + np.clip(2.5 * off, -0.4, 0.4)), -0.5, 0.5)),
                e,
                off,
            )

        if (
            s == "look"
        ):  # arms still down: up, they hide the box. Turn until it is in the middle of the picture, stand still, take 8 pictures
            goal = STOW
            k = math.radians(CAM_YAW)
            e = (
                self.bearing
                - k
                - math.asin(min((CAM[1] * math.cos(k) - CAM[0] * math.sin(k)) / math.hypot(ahead, side), 1))
            )
            w = float(np.clip(2 * e, -0.5, 0.5))
            v = -0.15 if ahead < FAR else 0.0
            self.ok = self.ok + DT if abs(e) < 0.05 and abs(b.speed) < 0.03 and abs(b.yaw_rate) < 0.05 else 0.0
            if self.ok > 0.3 and round(age / DT) % 4 == 0:
                self.pics.append(self.cam(b, spot))
            if len(self.pics) == 8:
                self.off, self.pics = find_box(np.vstack(self.pics), self.cam.blur), []
                if self.off is not None:
                    go("swing")
                else:
                    self.off = np.zeros(3)
                    self.tries += 1
                    self.ok = 0.0
            if self.tries > 4 or age > 20:
                self.why = "can't see the box"
                self.job = None
        elif s == "swing":  # arms level, well clear of the stand
            goal = travel
            v = -0.15 if ahead < FAR - 0.05 else 0.0
            if abs(self.arm - goal) < 0.02 and age > 1:
                go("close")
        elif (
            s == "close"
        ):  # A: get straight on the line. B: go in only if straight and centred, checked while the pads are still clear of the box
            goal = travel
            v, w, e, off = line(aim)
            if e > GATE:
                self.sure = False
            elif not self.sure:
                self.sure = abs(off) < 0.005 and abs(turn) < math.radians(2)
                if not self.sure:
                    self.tries += 1
                    go("again")
            elif e < 0.10 and abs(off) > 0.012:
                self.tries += 1
                go("again")
            self.ok = self.ok + DT if self.sure and abs(e) < NEAR and abs(b.speed) < 0.03 else 0.0
            if pick and self.ok:
                e = line(0.0, self.pads())[2]
                self.held = (
                    e if self.ok <= DT else self.held + 0.05 * (e - self.held)
                )  # how far the box centre is from the pads, for putting down. Only until the pads touch: after that the box moves with them
            if self.ok > 0.4:
                go("grip" if pick else "lower")
                self.sure = pick
        elif (
            s == "again"
        ):  # back out, steering onto the line on the way. No turning while the pads are round the box: that knocked it 2 cm sideways
            goal = travel
            v = -0.15
            _, _, e, off = line(0.0)
            w = float(np.clip(2 * (turn - np.clip(2.5 * off, -0.4, 0.4)), -0.5, 0.5)) if e > GATE - 0.04 else 0.0
            if e > 0.70:
                go("close")
        elif s == "grip":
            v = line(0.0)[0]
            if age > 0.8:
                if b.fb.tof < BOX_AT:
                    go("raise")
                else:
                    self.tries += 1
                    go("again")  # nothing between the pads
        elif (
            s == "raise"
        ):  # soft arm offers more lift until it rises 2 deg: now it carries the box, whatever that weighs. The lean follows the same number, so no surge
            goal, rate = self.lift(0.0), 0.4
            rise = b.fb.arm - b.pitch - goal
            self.ok = self.ok + DT if rise > math.radians(2) else 0.0
            if not self.up:  # rise: against where the arm would be with the box still on the stand, because leaning back lowers the hip 22 mm
                if rise < math.radians(2):
                    b.load += KG * DT / 1.5
                if self.ok > 0.2 or b.load > 1.6 * KG:
                    self.up = 1e-6
                    self.t0 = t
            else:
                b.load = float(
                    np.clip(b.load - 0.8 * SOFT * rise / (9.81 * REACH) * DT, 0, 2 * KG)
                )  # what the spring still holds up is the error of the weight
                if age > 3:
                    go("lift")
                    self.up = max(rise, 0) * REACH
                if age > 3 and b.load < 0.15:
                    self.why = "no box in the grip"
                    self.job = None
        elif s == "lift":
            self.up = min(0.05, self.up + 0.03 * DT)
            goal, rate = self.lift(self.up), 0.4
            if self.up >= 0.05 and age > 2:
                go("leave")
        elif (
            s == "lower"
        ):  # soft arm, like docking: at the stand let the carried weight go to 0 in 1.5 s; the lean follows the same number, so nothing drags the box
            e = line(aim, self.pads())[2]
            low = HOVER if not self.sure else -0.004
            self.up = max(low, self.up - 0.02 * DT)
            goal, rate = self.lift(self.up), 0.4
            v = float(np.clip(HOLDK * e, -0.08, 0.08))
            if not self.sure:  # wait 8 mm above the stand until the box is over the spot and still
                self.ok = self.ok + DT if self.up <= HOVER and abs(e) < 0.003 and abs(b.speed) < 0.03 else 0.0
                if self.ok > 0.3:
                    self.sure, self.ok = True, 0.0
                elif age > 10:
                    self.tries += 1
                    self.up = 0.035
                    go("again")
            elif self.up <= -0.004:
                b.load = max(0.0, b.load - KG * DT / 1.5)
                self.ok = self.ok + DT if b.load == 0 else 0.0
            if self.sure and self.ok > 0.3 and b.load == 0:
                self.arm = goal = b.fb.arm - b.pitch
                go("open")
        elif s == "open":
            if age > 0.8:
                go("leave")
        elif s == "leave":
            v = -0.2
            w = float(np.clip(2 * turn, -0.4, 0.4))
            goal = self.arm if pick else 0.0
            if ahead > FAR + 0.05:
                go("carry")
        elif s == "carry":
            goal = math.pi / 2 if pick else STOW
            v = 0.0
            if abs(self.arm - goal) < 0.02 and age > 0.5:
                self.job = None
        if b.load and s in ("swing", "carry"):
            left = goal - self.arm
            self.sw = min(getattr(self, "sw", 0.0) + 0.4 * DT, 0.5, math.sqrt(0.8 * abs(left)) + 0.02)
            rate = (
                self.sw
            )  # a loaded arm starts and stops gently: at 1 rad/s the robot shot forward at 0.8 m/s to stay under it
        else:
            self.sw = 0.0
        self.arm += np.clip(goal - self.arm, -rate * DT, rate * DT)
        shut = (
            pick
            and s in ("grip", "raise", "lift", "leave", "carry")
            or not pick
            and s in ("swing", "close", "again", "lower")
        )
        b.d.ctrl[self.sq] = GRIP if shut else 0.0
        b.step(v, w, arm=self.arm, level=True, soft=SOFT if s in ("raise", "lower", "open") else None)
        if self.tries > 4:
            self.why = "can't line up"
            self.job = None


def stand(world, x, y, yaw, name):
    """A stand whose front faces a robot standing at -x of it. The box belongs at its centre."""
    b = world.add_body(name=name, pos=[x, y, 0])
    b.quat = [math.cos(yaw / 2), 0, 0, math.sin(yaw / 2)]
    B = mujoco.mjtGeom.mjGEOM_BOX
    b.add_geom(
        type=B,
        pos=[0.02, 0, TOP - 0.01],
        size=[0.09, 0.24, 0.01],
        rgba=[0.55, 0.42, 0.3, 1],
        friction=[0.7, 0.005, 0.0001],
    )
    b.add_geom(type=B, pos=[0.06, 0, (TOP - 0.02) / 2], size=[0.04, 0.20, (TOP - 0.02) / 2], rgba=[0.4, 0.4, 0.45, 1])
    for g in (1, -1):
        b.add_geom(
            type=B,
            pos=[-0.071, g * 0.16, TOP - 0.045],
            size=[0.001, 0.0182, 0.036],
            contype=0,
            conaffinity=0,
            rgba=[1, 1, 1, 1],
        )  # tags


def parcel(world, name, x, y, z, yaw=0.0, rgba=(0.76, 0.55, 0.3, 1)):
    b = world.add_body(name=name, pos=[x, y, z])
    b.quat = [math.cos(yaw / 2), 0, 0, math.sin(yaw / 2)]
    b.add_freejoint()
    b.add_geom(type=mujoco.mjtGeom.mjGEOM_BOX, size=BOX, mass=KG, friction=[0.7, 0.005, 0.0001], rgba=rgba)


class Depth:
    """The front left depth camera. Only one on purpose: each camera is a few mm off in its own way. Within one that cancels, because box and table edge shift together; with the points of both put together the box got blurred and 2 of 20 were not recognised. Each point goes from the lens to the body (mounting) and on to the robot origin (level, on the axle; the lean comes from the IMU).
    Errors: stereo noise: robot.NOISE; ASSUMED 0.5 % scale and 0.3 deg mounting error, fixed per robot."""

    def __init__(self, m, rng, W=304, H=480, pre=""):
        self.r = mujoco.Renderer(m, H, W)
        self.r.enable_depth_rendering()
        self.o = mujoco.MjvOption()
        self.o.geomgroup[:] = 1
        self.rng, self.name = rng, pre + "cam_front"
        f = H / 2 / math.tan(math.radians(FOV[1]) / 2)
        u, v = np.meshgrid(np.arange(W), np.arange(H))
        self.ray = np.stack([(u - (W - 1) / 2) / f, -(v - (H - 1) / 2) / f, -np.ones((H, W))], -1)
        self.noise = NOISE / (f * 848 / H * 0.05)
        a, g = np.radians(0.3) * rng.normal(size=2)
        self.scale = 1 + 0.005 * rng.normal()
        self.X = (
            turn_y(a)
            @ np.array([[math.cos(g), -math.sin(g), 0], [math.sin(g), math.cos(g), 0], [0, 0, 1]])
            @ cam_axes("cam_front")
        )

    def __call__(self, b, spot):
        """Points near the stand, seen from the stand (x, y from its centre as the tags give it, z from the floor)."""
        self.r.update_scene(b.d, self.name, self.o)
        z = self.r.render().astype(float)
        near = (z > 0.3) & (z < 2)
        self.blur = 0.67 * self.noise * math.hypot(*spot[:2]) ** 2
        z = z * self.scale + self.rng.normal(size=z.shape) * z**2 * self.noise
        P = (self.ray[near] * z[near][:, None] @ self.X.T + CAM) @ turn_y(b.pitch).T + [
            LEG * math.sin(b.pitch),
            0,
            R + LEG * math.cos(b.pitch),
        ]
        c, s = math.cos(spot[2]), math.sin(spot[2])
        x, y = P[:, 0] - spot[0], P[:, 1] - spot[1]
        P = np.stack([c * x + s * y, -s * x + c * y, P[:, 2]], -1)
        return P[(abs(P[:, 0]) < 0.2) & (abs(P[:, 1]) < 0.35) & (P[:, 2] > 0.2)]


def turn_y(a):
    return np.array([[math.cos(a), 0, math.sin(a)], [0, 1, 0], [-math.sin(a), 0, math.cos(a)]])


def find_box(P, blur):
    """Where the box is on the stand: x, y, yaw from its centre. Measured from the edge of the top, seen in the same pictures: scale, mounting and lean errors cancel. None if it isn't clearly there.
    blur: how far the camera's noise puts half of the points off at this distance, m. The outline may be that fuzzy and 1.6 mm more; a fixed 4 mm fitted one camera only."""
    from scipy.optimize import least_squares

    x, y, z = P.T
    lip = (abs(y) > 0.13) & (abs(y) < 0.22) & (x < -0.03) & (z > 0.3) & (z < 0.4)
    if lip.sum() < 200:
        return None
    z = (
        z + TOP - np.percentile(z[lip], 99)
    )  # the height of the top is known: that takes out the height error a wrong lean gives
    rim = (z > TOP - 0.016) & (z < TOP - 0.004) & (abs(y) < 0.30) & (x < -0.03)
    box = (z > TOP + 0.03) & (z < TOP + 2 * BOX[2] - 0.02) & (abs(x) < 0.15) & (abs(y) < 0.15)
    if rim.sum() < 400 or box.sum() < 1000:
        return None
    k = least_squares(lambda q: x[rim] - q[0] - q[1] * y[rim], [np.median(x[rim]), 0], loss="soft_l1", f_scale=0.004).x
    a = -math.atan(k[1])
    c, s = math.cos(a), math.sin(a)
    along = lambda i: -s * x[i] + c * y[i]
    ends = np.percentile(along(rim), [0.5, 99.5])
    mid = ends.mean()
    Q = np.stack([c * x[box] + s * y[box] - k[0] * c - 0.07, along(box) - mid], -1)[:: max(1, int(box.sum()) // 1500)]
    if abs(ends[1] - ends[0] - 0.48) > 0.03:
        return None  # not the whole top in the picture: its middle would be wrong

    def gap(q):
        u = Q - q[:2]
        c, s = math.cos(q[2]), math.sin(q[2])
        L = np.abs(np.stack([c * u[:, 0] + s * u[:, 1], -s * u[:, 0] + c * u[:, 1]], -1)) - BOX[:2]
        return np.linalg.norm(np.maximum(L, 0), axis=1) + np.minimum(
            L.max(1), 0
        )  # distance to the outline of the box, seen from above

    f = least_squares(
        gap,
        [np.median(Q[:, 0]) + 0.05, np.median(Q[:, 1]), 0],
        loss="soft_l1",
        f_scale=0.0016 + blur,
        x_scale=[0.01, 0.01, 0.1],
    )
    return f.x if np.median(np.abs(gap(f.x))) < 0.0016 + blur else None


class Eye:
    """Where the front camera puts a stand. Errors as measured in check_tag.py: a fixed one per camera plus noise, 25 frames/s."""

    def __init__(self, rng):
        self.rng, self.fix, self.last, self.n = rng, rng.normal(size=3) * [0.007, 0.0026, 0.005], None, 0

    def see(self, bal, x, y, yaw):
        self.n += 1
        if self.last is None or self.n % 4 == 0:
            d = bal.d
            X = d.xmat[bal.b].reshape(3, 3)
            a = d.xpos[bal.b] - X[:, 2] * LEG
            h = math.atan2(X[1, 0], X[0, 0])
            dx, dy = x - a[0], y - a[1]
            c, s = math.cos(h), math.sin(h)
            far = math.hypot(dx, dy)
            new = np.array(
                [
                    (c * dx + s * dy) * (1 + self.fix[0]),
                    -s * dx + c * dy + self.fix[1] * far,
                    math.remainder(yaw - h, math.tau) + self.fix[2],
                ]
            ) + self.rng.normal(size=3) * [0.002 * far, 0.0004, 0.003]
            self.last = new if self.last is None else self.last + 0.5 * (new - self.last)
        return self.last


SIDE, TURN = (
    float(os.environ.get("SIDE", 0.30)),
    float(os.environ.get("TURN", 0.262)),
)  # how far off navigation may leave the robot, m and rad
OFF, SKEW = (
    float(os.environ.get("OFF", 0.03)),
    float(os.environ.get("SKEW", 0.175)),
)  # how badly the box was left on the stand, m and rad


def trial(seed, show=False, frame=None):
    import robot

    rng = np.random.default_rng(seed)
    s = robot.load(os.path.join(HERE, "zing.xml"))
    s.delete(s.body("box"))
    w = s.worldbody
    stand(w, 0, 0, 0, "stand")
    parcel(w, "parcel", *rng.uniform(-OFF, OFF, 2), TOP + BOX[2] + 0.001, rng.uniform(-SKEW, SKEW))
    m = s.compile()
    d = mujoco.MjData(m)
    b = Balance(m, d, "", math.radians(0.3) * rng.normal())
    eye = Eye(rng)
    H = Handler(b, cam=Depth(m, np.random.default_rng(seed + 10**6)))
    x, y, yaw, th = rng.uniform(-1.15, -0.95), rng.uniform(-SIDE, SIDE), rng.uniform(-TURN, TURN), b.rest(STOW)
    cy, sy, ct, st = math.cos(yaw / 2), math.sin(yaw / 2), math.cos(th / 2), math.sin(th / 2)
    d.qpos[:7] = [x, y, R + LEG * math.cos(th), cy * ct, -sy * st, cy * st, sy * ct]
    d.qpos[b.jq] = STOW
    H.arm = STOW - th
    mujoco.mj_forward(m, d)
    b.sense()
    box = d.body("parcel")
    H.start("pick", 0.0)
    i, last, jobs = 0, None, ["place"]
    while d.time < 90:
        if i % 5 == 0:
            H.tick(d.time, eye.see(b, 0, 0, 0))
            if show and (H.job, H.step) != last:
                last = (H.job, H.step)
                print(
                    f"{d.time:5.1f} s  {H.job} {H.step:6s} pitch {math.degrees(b.pitch):6.1f} deg, arm {math.degrees(H.arm):5.1f} deg, box at x {1000 * box.xpos[0]:5.0f} y {1000 * box.xpos[1]:4.0f} z {1000 * box.xpos[2]:4.0f} mm"
                )
            if H.job is None:
                if H.why:
                    return False, H.why
                if jobs:
                    if box.xpos[2] < 0.6:
                        return False, "box not held"
                    H.start(jobs.pop(), d.time)
                else:
                    e = math.hypot(*box.xpos[:2]) * 1000
                    sq = math.degrees(math.atan2(box.xmat[3], box.xmat[0]))
                    ok = abs(box.xpos[2] - TOP - BOX[2]) < 0.005 and e < 30
                    return ok, f"put down {e:.0f} mm off, {sq:+.1f} deg turned, {d.time:.0f} s, {H.tries} re-tries"
        if frame:
            frame(m, d, H)
        mujoco.mj_step(m, d)
        i += 1
        if d.xmat[b.b][8] < 0.5:
            return False, f"fell in {H.job} {H.step}"
    return False, f"out of time in {H.job} {H.step}"


if __name__ == "__main__":
    n = int(sys.argv[1]) if len(sys.argv) > 1 else 0
    if not n:
        print(trial(0, True))
        sys.exit()
    from concurrent.futures import ProcessPoolExecutor

    with ProcessPoolExecutor(5) as ex:
        R_ = list(ex.map(trial, range(n)))
    for k, (ok, why) in enumerate(R_):
        print("" if ok else f"seed {k}: {why}\n", end="")
    E = [float(w.split()[2]) for o, w in R_ if o]
    print(
        f"{sum(o for o, _ in R_)}/{n} picked, carried and put down; off by (mm): median {np.median(E):.1f}, 95 % {np.percentile(E, 95):.1f}, worst {max(E):.0f}"
    )
    sys.exit(int(sum(o for o, _ in R_) < 0.95 * n))
