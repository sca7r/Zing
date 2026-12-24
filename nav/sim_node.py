"""Zing in the MuJoCo warehouse as a ROS 2 robot: takes /cmd_vel, gives what the real sensors would. Started by nav.launch.py.

Frames: map -> odom (RTAB-Map) -> base_link (ego.py; level, on the floor under the axle) -> body (tilts with the IMU) -> cameras, lidar.
With ming:=true Ming stands parked in the same world, /mingle (Bool) starts and ends the joint drive, and /mingle_state reports it. Once
joined, /cmd_vel moves the pair (it stays the motion of Zing's own axle) and Ming is masked out of Zing's sensors.
Truth goes out only on /truth (x, y, yaw, collisions so far, fell) for the checks; nothing in the navigation reads it.
"""

import collections, math, os, sys, time
from concurrent.futures import ThreadPoolExecutor

HERE = os.path.dirname(os.path.abspath(__file__))
ZING = os.path.join(HERE, "..")
sys.path += [
    os.path.join(ZING, "sim"),
    os.path.join(ZING, ".venv", "lib", f"python3.{sys.version_info[1]}", "site-packages"),
]
import mujoco, numpy as np, rclpy
from geometry_msgs.msg import Polygon, Point32
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import CameraInfo, Image, PointCloud2, PointField
from std_msgs.msg import Bool, Float64MultiArray, String
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

sys.path += [os.path.join(ZING, "..", "mingle", "sim")]
import dock, mingle, protocol as P, small_hall, robot
from control import DT, LEG, R, Balance

W, H, FOVY = (
    304,
    480,
    robot.FOV[1],
)  # ponytail: a third of the real camera's pixels (mounted vertically), for a VM without GPU. At 184 x 320 some views had 40 corners and Zing could not recognise its place
ARM = {"stowed": -math.pi / 2, "overhead": math.pi / 2}  # empty: arms down between the legs, out of every sensor's view
SPAWN = {"map": (0.0, 0.0, 0.0), "localize": (3.0, 4.0, 2.0)}

WAREHOUSE = os.environ.get("WORLD") == "warehouse"
REC = os.environ.get("REC")
HALL = os.environ.get("HALL")
HALL = (
    int(HALL) if HALL and HALL.isdigit() else HALL
)  # HALL=7: random hall number 7 instead of the film's, HALL=demo: the hall of the browser demo; REC: file for the joint angles, 25 a second, to film the drive afterwards
TYRES = int(os.environ.get("TYRES", 1))  # another number: another pair of tyres
MING = (6.0, 3.0, -math.pi / 2)  # parked here, facing down the aisle
SOLO_SHAPE, PAIR_SHAPE = (
    [(0.25 * math.cos(a), 0.25 * math.sin(a)) for a in np.arange(0, 6.28, 0.4)],
    [(0.86, 0.25), (0.86, -0.25), (-0.15, -0.25), (-0.15, 0.25)],
)  # outlines for Nav2, from Zing's axle
STOWED = -math.pi / 2


def build(arm, ming):
    if ming:
        s = mingle.join(1.3)
        dock.lock_geoms(s)
    else:
        s = robot.load(os.path.join(ZING, "sim", "zing.xml"))
    if arm == "stowed" and not ming:
        s.delete(s.body("box"))
    if WAREHOUSE:  # the big hall of the story film; its geoms carry their own contact settings
        import warehouse

        People.known = warehouse.furnish(s, HALL)
        SPAWN["map"] = (
            (2.6, 6.0, 0.0)
            if HALL == "demo"
            else warehouse.spots(People.known, 1, 0)[0]
            if HALL is not None
            else SPAWN["map"]
        )
        warehouse.light(s, 1.0 if HALL in (None, "demo") else np.random.default_rng(HALL).uniform(0.6, 1.15))
        People.add(s.worldbody)
        s.visual.quality.shadowsize = 1024
        return s.compile()
    small_hall.furnish(s)
    w = s.worldbody
    w.add_geom(
        type=mujoco.mjtGeom.mjGEOM_BOX, pos=[3.0, 0.15, 0.125], size=[0.15, 0.15, 0.125], rgba=[0.7, 0.5, 0.3, 1]
    )  # a low carton in the aisle, below the lidar's view close up
    for g in w.geoms:
        if g.type == mujoco.mjtGeom.mjGEOM_BOX:
            g.contype = g.conaffinity = 1
    return s.compile()


class People:
    """Workers who walk to random places at 0.7 to 1.2 m/s, stand there a moment and go on. They go round racks. With a robot or somebody else in front they stop, and after 1.5 s they turn round and walk their round the other way: standing still, three of them once locked a robot into an aisle for good. The robot is told nothing: it has to see them."""

    N, known = int(os.environ.get("PEOPLE", 0)), []

    @classmethod
    def add(c, w):
        for k in range(c.N):
            b = w.add_body(name=f"person{k}", mocap=True, pos=[-5 - k, 0, 0])
            C, E = mujoco.mjtGeom.mjGEOM_CAPSULE, mujoco.mjtGeom.mjGEOM_ELLIPSOID
            blue, vest = (
                [0.18, 0.25, 0.40, 1],
                [[0.98, 0.62, 0.05, 1], [0.55, 0.85, 0.15, 1], [0.95, 0.35, 0.15, 1]][k % 3],
            )
            for t, p, z, q in (
                (C, [0, 0.1, 0.45], [0.075, 0.38, 0], blue),
                (C, [0, -0.1, 0.45], [0.075, 0.38, 0], blue),
                (C, [0, 0, 1.18], [0.17, 0.2, 0], vest),
                (C, [0, 0.24, 1.12], [0.05, 0.25, 0], vest),
                (C, [0, -0.24, 1.12], [0.05, 0.25, 0], vest),
                (E, [0, 0, 1.63], [0.09, 0.08, 0.12], [0.86, 0.66, 0.52, 1]),
                (E, [0, 0, 1.70], [0.11, 0.1, 0.08], [0.97, 0.97, 0.97, 1]),
            ):
                b.add_geom(type=t, pos=p, size=z, rgba=q)

    def __init__(self, m, d, seed):
        import warehouse as W

        rng = np.random.default_rng(seed)
        M = W.Map(self.known, 0.35)
        self.d, self.P = d, []

        def spot():
            while True:
                p = rng.uniform([W.X0 + 0.5, W.Y0 + 0.5], [W.X1 - 0.5, W.Y1 - 0.5])
                if M.near(p)[0] > 0.5:
                    return p

        for k in range(
            self.N
        ):  # a round of 6 random places, worked out beforehand: planning takes too long to do while driving
            legs = []
            stops = [spot() for _ in range(6)]
            stops.append(stops[0])
            for a, b in zip(stops, stops[1:]):
                q = M.plan(a, b)
                legs += [] if q is None else [(q, rng.uniform(1, 5))]
            self.P.append(
                dict(
                    id=m.body_mocapid[m.body(f"person{k}").id],
                    legs=legs,
                    leg=0,
                    s=0.0,
                    wait=0.0,
                    way=1,
                    held=0.0,
                    v=rng.uniform(0.7, 1.2),
                    yaw=0.0,
                )
            )

    def walk(self, dt, robots):
        for p in self.P:
            q, rest = p["legs"][p["leg"]]
            i = min(int(p["s"] / 0.05), len(q) - 1)
            at = p["at"] = q[i]
            ahead = q[min(max(i + 8 * p["way"], 0), len(q) - 1)] - at
            n = np.linalg.norm(ahead)
            if n > 0.05:
                p["yaw"] += math.remainder(math.atan2(ahead[1], ahead[0]) - p["yaw"], math.tau) * min(1, 5 * dt)
            near = any(
                np.hypot(*(r - at)) < d and (r - at) @ ahead > c * n * np.hypot(*(r - at))
                for d, c, them in (  # c: a robot counts anywhere in front, a colleague only within 60 degrees: side by side, two held each other for good
                    (0.9, 0, robots),
                    (0.8, 0.5, [o["at"] for o in self.P if o is not p and "at" in o]),
                )
                for r in them
            )
            if p["way"] > 0 and i >= len(q) - 1 or p["way"] < 0 and p["s"] <= 0:
                p["wait"] += dt
                if p["wait"] > rest:
                    leg = (p["leg"] + p["way"]) % len(p["legs"])
                    p.update(leg=leg, wait=0.0, s=0.0 if p["way"] > 0 else 0.05 * (len(p["legs"][leg][0]) - 1))
            elif near:
                p["held"] += dt
                if p["held"] > 1.5:
                    p.update(way=-p["way"], held=0.0)
            else:
                p["held"] = 0.0
                p["s"] = max(0.0, p["s"] + p["way"] * p["v"] * dt)
            self.d.mocap_pos[p["id"]] = [*at, 0]
            self.d.mocap_quat[p["id"]] = [math.cos(p["yaw"] / 2), 0, 0, math.sin(p["yaw"] / 2)]


class Unit(dock.Robot):
    """One robot that can dock: arms down and following cmd while alone, dock.py's behaviour from the meeting point on."""

    def start(self, x, y, yaw):
        th = self.bal.rest(STOWED)
        a = self.m.joint(self.pre + "root").qposadr[0]
        cy, sy, ct, st = math.cos(yaw / 2), math.sin(yaw / 2), math.cos(th / 2), math.sin(th / 2)
        self.arm, self.cmd_vel = STOWED, (0.0, 0.0)
        self.d.qpos[a : a + 7] = [x, y, R + LEG * math.cos(th), cy * ct, -sy * st, cy * st, sy * ct]
        self.d.qpos[self.bal.jq] = STOWED

    def act(self, t):
        s = self.peer.state
        goal = STOWED if s in (P.SOLO, P.PAIR) else self.bal.rest_level()
        self.arm += np.clip(goal - self.arm, -1.2 * DT, 1.2 * DT)
        self.peer.arms_up = s != P.MEET or abs(goal - self.arm) < 0.01
        if self.peer.rigid or s not in (P.SOLO, P.PAIR, P.MEET):
            super().act(t)
            self.arm = self.d.qpos[self.bal.jq]
        else:
            self.bal.step(*(self.cmd_vel if s in (P.SOLO, P.PAIR) else (0, 0)), arm=self.arm, level=False)


class Sim:
    pre = ""  # name prefix of this robot in the model: "ming_" for Ming in ../mingle/demo

    def __init__(self, node, arm, spawn, ming):
        self.n, self.m = node, build(arm, ming)
        m = self.m
        self.d = d = mujoco.MjData(m)
        self.rng = np.random.default_rng(1)
        self.q = ARM[arm]
        self.bal = Balance(m, d)
        self.cmd, self.cmd_t = (0.0, 0.0), -9.0
        th = self.bal.rest(self.q)
        x, y, yaw = SPAWN[spawn] = (
            tuple(map(float, os.environ["SPAWN"].split(","))) if "SPAWN" in os.environ else SPAWN[spawn]
        )
        cy, sy, ct, st = math.cos(yaw / 2), math.sin(yaw / 2), math.cos(th / 2), math.sin(th / 2)
        d.qpos[:7] = [x, y, R + LEG * math.cos(th), cy * ct, -sy * st, cy * st, sy * ct]
        d.joint("swing").qpos = self.q
        mujoco.mj_forward(m, d)
        self.units = None
        if ming:
            for p in ("", "ming_"):
                a = m.actuator(p + "squeeze")
                a.gainprm[0], a.biasprm[1], a.biasprm[2] = dock.LOCK_KP, -dock.LOCK_KP, -200
            Z, G = self.units = [Unit(m, d, k, self.rng) for k in (0, 1)]
            self.bal = Z.bal
            Z.start(*SPAWN[spawn])
            G.start(*MING)
            mujoco.mj_forward(m, d)
            Z.bal.sense()
            G.bal.sense()
            self.said = node.create_publisher(String, "/mingle_state", 1)
            self.feet = [node.create_publisher(Polygon, f"/{c}_costmap/footprint", 1) for c in ("local", "global")]
            node.create_subscription(Bool, "/mingle", lambda b: setattr(Z.peer, "want", b.data), 1)
            self.ming_at = [
                MING[0] + self.rng.normal(0, 0.03),
                MING[1] + self.rng.normal(0, 0.03),
                MING[2] + self.rng.normal(0, 0.017),
            ]  # Ming's own localisation: error as measured for Zing in check_nav.py
        if (
            arm == "overhead"
        ):  # 1 kg box gripped above the robot; the balance controller finds the new rest lean through its integrator
            Y = d.body("yoke")
            a = m.jnt_qposadr[m.body_jntadr[m.body("box").id]]
            d.qpos[a : a + 7] = [*(Y.xpos + Y.xmat.reshape(3, 3) @ [0.32, 0, 0]), *Y.xquat]
            d.ctrl[m.actuator("squeeze").id] = 0.010
        self.odo = (
            np.array(SPAWN["map"]) if spawn == "map" else np.zeros(3)
        )  # a new map gets the simulator's coordinates, so that check_nav.py can compare
        self.bias = self.rng.normal(0, 0.003)
        self.tyre = 1 + np.random.default_rng(TYRES).normal(
            0, 0.02, 2
        )  # each tyre rolls a little more or less than its size says (wear, load, floor): 2 % one sigma, ASSUMED
        self.hits = 0
        self.touch = False
        self.queue = collections.deque()
        self.robot = m.body_rootid == m.body("base").id
        self.floor = {i for i in range(m.ngeom) if m.geom(i).name == "floor" or m.geom(i).name.startswith("ramp")}
        self.log = []
        self.people = People(m, d, int(os.environ.get("SEED", 1)))
        self.wheels = {i for i in range(m.nbody) if "wheel" in m.body(i).name}
        self.lidar = m.body("lidar").id
        self.sensors(node)

    def sensors(self, node):
        """Cameras, lidar and what is published."""
        m = self.m
        # Drawing takes half of the computing time, and a picture is only due 60 to 100 ms later: a thread of its own draws while the physics goes on.
        # A graphics context belongs to one thread, so that thread makes the renderers too.
        self.painter, self.grain = ThreadPoolExecutor(1), np.random.default_rng(self.rng.integers(1 << 32))
        self.rgb, *deep = self.painter.submit(
            lambda: [mujoco.Renderer(m, *size) for size in ((H, W), (H, W), (H, W), (W, H))]
        ).result()  # the rear camera lies on its side
        self.eyes = dict(zip(("front", "front_R", "rear"), deep))
        for e in deep:
            e.enable_depth_rendering()
            e.scene.flags[mujoco.mjtRndFlag.mjRND_SHADOW] = 0
        self.opt = mujoco.MjvOption()
        self.opt.flags[mujoco.mjtVisFlag.mjVIS_RANGEFINDER] = 0
        self.f = H / 2 / math.tan(math.radians(FOVY / 2))
        az, el = np.meshgrid(np.radians(np.arange(0, 360, 2)), np.radians(np.linspace(-7, 52, 20)))
        self.rays = np.stack([np.cos(el) * np.cos(az), np.cos(el) * np.sin(az), np.sin(el)], -1).reshape(
            -1, 3
        )  # Mid-360 field of view
        body = next(
            g for g in range(m.ngeom) if m.geom_type[g] == mujoco.mjtGeom.mjGEOM_MESH and m.geom_bodyid[g] == self.bal.b
        )
        k = mujoco.MjData(m)
        mujoco.mj_kinematics(m, k)
        X = k.xmat[self.lidar].reshape(
            3, 3
        )  # the CAD's body mesh has the lidar's housing in it, 5.5 cm at most from its middle:
        self.shadow = np.array(
            [mujoco.mj_rayMesh(m, k, body, k.xpos[self.lidar] + X @ u * 0.056, X @ u) >= 0 for u in self.rays]
        )  # look from just outside for what the own body blocks (it never moves against the lidar), and leave the body out of scan()

        def pixels(w, h, f):
            u, v = (a.flatten() for a in np.meshgrid(np.arange(0, w, 6), np.arange(0, h, 6)))
            return u, v, np.stack([(u - (w - 1) / 2) / f, (v - (h - 1) / 2) / f, np.ones(u.size)], -1)

        self.uv, self.uv_lying = (
            pixels(W, H, self.f),
            pixels(H, W, W / 2 / math.tan(math.radians(robot.CAMS["cam_rear"][3] / 2))),
        )
        P = lambda t, n_, k=5: node.create_publisher(t, n_, k)
        self.p = dict(
            clock=P(Clock, "/clock", 10),
            odom=P(Odometry, "/wheel_odom"),
            rgb=P(Image, "/camera/rgb"),
            depth=P(Image, "/camera/depth"),
            info=P(CameraInfo, "/camera/info"),
            lidar=P(PointCloud2, "/lidar"),
            front=P(PointCloud2, "/points_front"),
            front_R=P(PointCloud2, "/points_front_R"),
            rear=P(PointCloud2, "/points_rear"),
            truth=P(Float64MultiArray, "/truth"),
        )
        self.tf = TransformBroadcaster(node)
        fixed = [self.frame("body", "lidar", robot.LIDAR, [1, 0, 0, 0])]
        for name, (p, *_) in robot.CAMS.items():
            q = np.zeros(4)
            mujoco.mju_mat2Quat(q, (robot.cam_axes(name) @ np.diag([1.0, -1, -1])).flatten())
            fixed.append(self.frame("body", name, p, q))
        self.st = StaticTransformBroadcaster(node)
        self.st.sendTransform(fixed)
        node.create_subscription(Twist, "/cmd_vel", self.on_cmd, 1)

    def on_cmd(self, c):
        self.cmd, self.cmd_t = (c.linear.x, c.angular.z), self.d.time

    def now(self, t=None):
        t = self.d.time if t is None else t
        s = int(t)
        return dict(sec=s, nanosec=int((t - s) * 1e9))

    def head(self, h, frame, t=None):
        h.stamp.sec, h.stamp.nanosec = self.now(t).values()
        h.frame_id = frame

    def frame(self, a, b, p, q):
        t = TransformStamped()
        self.head(t.header, a)
        t.child_frame_id = b
        v, r = t.transform.translation, t.transform.rotation
        v.x, v.y, v.z = map(float, p)
        r.w, r.x, r.y, r.z = map(float, q)
        return t

    def cloud(self, frame, pts, t=None):
        c = PointCloud2()
        self.head(c.header, frame, t)
        c.height, c.width, c.point_step = 1, len(pts), 12
        c.row_step = 12 * len(pts)
        c.is_dense = True
        c.fields = [PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1) for i, n in enumerate("xyz")]
        c.data = pts.astype(np.float32).tobytes()
        return c

    def control(self):  # 100 Hz
        v, w = self.cmd if self.d.time - self.cmd_t < 0.5 else (0.0, 0.0)
        b = self.bal
        if self.units:
            self.dock_step(v, w)
        else:
            b.step(v, w, arm=self.q, level=False)
        self.odometry()

    def odometry(self):
        """Wheels and gyro since the last call; counts touches."""
        b = self.bal
        yr = b.yaw_rate + self.bias + self.rng.normal(0, 0.01)
        fx, fy = self.wheel_odometry(yr)
        c, s = math.cos(self.odo[2]), math.sin(self.odo[2])
        self.odo += [(fx * c - fy * s) * DT, (fx * s + fy * c) * DT, yr * DT]
        touch = any(self.crash(c) for c in self.contacts())
        self.hits += touch and not self.touch
        self.touch = touch

    def wheel_odometry(self, w):
        """Axle velocity (forward, left) from wheel speeds and steering angles."""
        out = []
        for i, (s, side) in enumerate((("L", 1), ("R", -1))):
            j = self.d.joint(f"{self.pre}steer_{s}")
            q, a = j.qpos[0], self.d.qvel[self.bal.jw[i]] * R * self.tyre[i] + side * robot.OFFSET * (w + j.qvel[0])
            out.append((a * math.cos(q) + w * side * mingle.LEG_Y, a * math.sin(q)))
        fx, fy = np.mean(out, 0)
        return fx + (
            self.bal.speed - self.d.qvel[self.bal.jw].mean() * R
        ), fy  # last term: wheel turning caused by the body pitching

    def dock_step(self, v, w):
        Z, G = self.units
        t = self.d.time
        Z.cmd_vel = (v, w)
        k = round(t / DT)
        if k % 4 == 0:
            Z.look()
            G.look()
        if k % 2 == 0:
            for r, o, pose in ((Z, G, (0, 0, 0)), (G, Z, self.ming_at)):
                ch, _ = r.tick(t, (v, w * mingle.HIP_GAP / 2, w))
                r.peer.seq -= 1
                msg = r.say(pose)
                if self.rng.random() > dock.ERR["loss"]:
                    o.inbox.append((t + self.rng.uniform(0.005, dock.ERR["delay"]), msg))
                if ch:
                    self.n.get_logger().warn(
                        f"{'Ming' if r.pre else 'Zing'} {P.NAMES[r.peer.state]} {r.peer.fail if r.peer.state in (P.SOLO, P.BACKOFF) else ''}"
                    )
            joined = Z.peer.rigid
            self.robot = np.isin(self.m.body_rootid, [self.m.body("base").id] + [self.m.body("ming_base").id] * joined)
            p = Z.peer.peer
            if k % 50 == 0:
                self.said.publish(
                    String(
                        data=f"{P.NAMES[Z.peer.state]} {P.NAMES[G.peer.state]} "
                        + (f"{p.x:.3f} {p.y:.3f} {p.yaw:.4f}" if p else "")
                    )
                )
                for f in self.feet:
                    f.publish(
                        Polygon(
                            points=[Point32(x=float(x), y=float(y)) for x, y in (PAIR_SHAPE if joined else SOLO_SHAPE)]
                        )
                    )
        Z.act(t)
        G.act(t)

    def hide_ming(self, z, cam):
        """Blank the depth pixels that fall inside Mingle's own outline."""
        if not (self.units and self.units[0].peer.rigid and cam != "cam_rear"):
            return z
        u, v = np.meshgrid((np.arange(W) - (W - 1) / 2) / self.f, (np.arange(H) - (H - 1) / 2) / self.f)
        p = np.stack([u * z, v * z, z], -1) @ (robot.cam_axes(cam) @ np.diag([1.0, -1, -1])).T + robot.CAMS[cam][0]
        return np.where((p[..., 0] < 0.95) & (abs(p[..., 1]) < 0.32), 0, z)

    def contacts(self):
        return self.d.contact[: self.d.ncon]

    def crash(self, c):  # the robot against anything but wheels on the floor
        a, b = (
            0 if self.m.body(self.m.geom_bodyid[g]).name.startswith("person") else self.m.geom_bodyid[g]
            for g in (c.geom1, c.geom2)
        )
        mine = {a, b} - {0}
        return (
            0 in (a, b)
            and mine
            and self.m.body(list(mine)[0]).name != "box"
            and not (self.floor & {c.geom1, c.geom2} and mine <= self.wheels)
        )

    def state(self):  # 50 Hz
        b, o = self.bal, self.odo
        self.p["clock"].publish(Clock(clock=rclpy.time.Time(seconds=self.d.time).to_msg()))
        m = Odometry()
        self.head(m.header, "odom")
        m.child_frame_id = "base_link"
        m.pose.pose.position.x, m.pose.pose.position.y = o[:2]
        m.pose.pose.orientation.z, m.pose.pose.orientation.w = math.sin(o[2] / 2), math.cos(o[2] / 2)
        m.twist.twist.linear.x, m.twist.twist.angular.z = float(b.speed), float(b.yaw_rate)
        for i, c in ((0, 1e-3), (7, 1e-3), (35, 1e-3)):
            m.pose.covariance[i] = m.twist.covariance[i] = c
        for i in (14, 21, 28):
            m.pose.covariance[i] = m.twist.covariance[i] = 1e-3
        self.p["odom"].publish(m)
        z = [R + LEG * math.cos(b.pitch) * math.cos(b.roll)]
        self.tf.sendTransform(
            [
                self.frame(
                    "base_link",
                    "body",
                    (LEG * math.sin(b.pitch), 0, *z),
                    (math.cos(b.pitch / 2) * math.cos(b.roll / 2), math.sin(b.roll / 2), math.sin(b.pitch / 2), 0),
                )
            ]
        )
        X = self.d.xmat[b.b].reshape(3, 3)
        a = self.d.xpos[b.b] - X[:, 2] * LEG
        self.p["truth"].publish(
            Float64MultiArray(data=[a[0], a[1], math.atan2(X[1, 0], X[0, 0]), float(self.hits), float(X[2, 2] < 0.6)])
        )

    def scan(self):  # 10 Hz
        X = self.d.xmat[self.lidar].reshape(3, 3)
        n = len(self.rays)
        g, r = np.zeros(n, np.int32), np.zeros(n)
        mujoco.mj_multiRay(
            self.m,
            self.d,
            self.d.xpos[self.lidar].copy(),
            (self.rays @ X.T).flatten(),
            np.array([1, 1, 0, 0, 0, 0], np.uint8),
            1,
            self.bal.b,
            g,
            r,
            None,
            n,
            10.0,
        )
        ok = (g >= 0) & (r > 0.1) & ~self.shadow
        ok[ok] &= ~self.robot[self.m.geom_bodyid[g[ok]]]
        r = r + self.rng.normal(0, 0.015, n)
        self.p["lidar"].publish(
            self.cloud("lidar", self.rays[ok] * r[ok, None])
        )  # the robot's own shape is masked out, as in the real driver

    def look(self):  # 5 Hz
        """Takes the pictures: what is where is noted now, the painter draws it, and show() publishes it when it is due."""
        delay = self.rng.uniform(
            0.06, 0.10
        )  # ASSUMED: 40 ms in the camera (maker, Gemini 335Le) + USB + driver; measure on the real one
        self.turn = not getattr(
            self, "turn", True
        )  # the rear camera every second time: it only guards the slow steps back
        cams = (("front", "cam_front"), ("front_R", "cam_front_R"), ("rear", "cam_rear"))[: 2 + self.turn]
        for topic, cam in cams:
            self.eyes[topic].update_scene(self.d, self.pre + cam, self.opt)
        self.rgb.update_scene(self.d, self.pre + "cam_front", self.opt)
        self.queue.append((self.d.time + delay, self.painter.submit(self.draw, self.d.time, cams)))

    def show(self):
        """Publishes the pictures that are due by now, with the time they were taken on them."""
        while self.queue and self.queue[0][0] <= self.d.time:
            for key, msg in self.queue.popleft()[1].result():
                self.p[key].publish(msg)

    def draw(self, t, cams):
        out = []
        for topic, cam in cams:
            z = self.eyes[topic].render().astype(np.float32)
            sky = z > 8
            z += self.grain.normal(size=z.shape) * z**2 * robot.NOISE / (self.f * 848 / H * 0.05)
            z = self.hide_ming(np.where((z > 0.3) & (z < 6) & ~sky, z, 0), cam)  # stereo noise as in nav/small_hall.py
            # sky: the noise grows with distance squared, so without this mask a pixel of open sky (400 m) now and then landed 1 m ahead: a ghost obstacle
            u, v, ray = self.uv_lying if topic == "rear" else self.uv
            k = z[v, u]
            near = (k > 0) & (k < 3)
            out.append((topic, self.cloud(cam, ray[near] * k[near, None], t)))
            if topic == "front":
                for key, a, enc in (
                    ("rgb", (self.rgb.render() @ [0.299, 0.587, 0.114]).astype(np.uint8), "mono8"),
                    ("depth", (z * 1000).astype(np.uint16), "16UC1"),
                ):
                    i = Image()
                    self.head(i.header, cam, t)
                    i.height, i.width, i.encoding, i.step = H, W, enc, a.nbytes // H
                    i.data = a.tobytes()
                    out.append((key, i))
                c = CameraInfo()
                self.head(c.header, cam, t)
                c.height, c.width, c.distortion_model, c.d = H, W, "plumb_bob", [0.0] * 5
                f, cx, cy = self.f, (W - 1) / 2, (H - 1) / 2
                c.k = [f, 0.0, cx, 0.0, f, cy, 0.0, 0.0, 1.0]
                c.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
                c.p = [f, 0.0, cx, 0.0, 0.0, f, cy, 0.0, 0.0, 0.0, 1.0, 0.0]
                out.append(("info", c))
        return out

    def run(self):
        t0, i = time.time(), 0
        self.m.opt.timestep = 0.002
        while rclpy.ok():
            if i % 5 == 0:
                self.control()
                rclpy.spin_once(self.n, timeout_sec=0)
            if i % 10 == 0:
                self.people.walk(
                    0.02, [self.d.xpos[self.bal.b][:2]] + ([self.d.body("ming_base").xpos[:2]] if self.units else [])
                )
                self.state()
            if i % 50 == 0:
                self.scan()
            if i % 100 == 0:
                self.look()
            self.show()
            if REC and i % 20 == 0:
                self.log.append(
                    (
                        self.d.time,
                        self.d.qpos.astype(np.float32),
                        np.hstack([self.d.mocap_pos, self.d.mocap_quat]).astype(np.float32),
                    )
                )
            mujoco.mj_step(self.m, self.d)
            i += 1
            late = t0 + self.d.time - time.time()
            if late > 0.002:
                time.sleep(late)
            elif late < -1:
                t0 = time.time() - self.d.time
                self.n.get_logger().warn("slower than real time", throttle_duration_sec=20.0)


if __name__ == "__main__":
    rclpy.init()
    node = rclpy.create_node("sim")
    arm = node.declare_parameter("arm", "stowed").value
    mode = node.declare_parameter("mode", "map").value
    ming = node.declare_parameter("ming", False).value
    sim = Sim(node, arm, mode, ming)
    try:
        sim.run()
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException, rclpy._rclpy_pybind11.RCLError):
        pass  # the last: Ctrl-C between two publishes
    if REC:
        np.savez_compressed(REC, t=[x[0] for x in sim.log], q=[x[1] for x in sim.log], mocap=[x[2] for x in sim.log])
