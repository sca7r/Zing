"""Where am I? After switching on, on a finished map: finds the place whose walls fit what the lidar sees, anywhere in the map.  /lidar + /odom -> /initialpose, which RTAB-Map takes as its position.
The camera alone recognised a place only within half a metre of an old picture, facing the same way. It may still be first; then this node only checks it: where two places look alike to the lidar, the camera decides between them.
After that it keeps watching: when the walls no longer fit the position (picked up and carried off, or a wrong recognition), it says so and searches again.  /awake: true = the position fits, false = lost.
Scans are joined while the robot turns and drives, until one place fits clearly better than every other one: look-alike aisles give no answer instead of a wrong one.  wake.py check"""

import math, sys, sqlite3, zlib, numpy as np
from scipy.ndimage import distance_transform_edt
from ego import walls, rel, add, rot, turn

CELL, LEAD, FIT, LOST, JOIN = (
    0.05,
    0.06,
    0.5,
    0.6,
    15,
)  # map cell, m; by how much the best place must beat the next (share of points that fit); least share; below this share (with 25 cm of slack) the robot is lost; scans joined, one a second
STEPS = np.array([(i, j, k) for i in (-1, 0, 1) for j in (-1, 0, 1) for k in (-1, 0, 1)])


def load(db):
    """Finished map: wall points and the places it was seen from."""
    c = sqlite3.connect(f"file:{db}?mode=ro", uri=True)
    ids, p = c.execute("select opt_ids, opt_poses from Admin").fetchone()
    pose = dict(
        zip(
            np.frombuffer(zlib.decompress(ids[:-12]), np.int32).tolist(),
            (
                (m[3], m[7], math.atan2(m[4], m[0]))
                for m in np.frombuffer(zlib.decompress(p[:-12]), np.float32).reshape(-1, 12)
            ),
        )
    )
    W = []
    for i, s, inf in c.execute("select id, scan, scan_info from Data where scan is not null"):
        if i in pose:
            M = np.frombuffer(inf, np.float32)[-12:].reshape(3, 4)
            W.append(
                rot(
                    walls(np.frombuffer(zlib.decompress(s[:-12]), np.float32).reshape(-1, 3) @ M[:, :3].T + M[:, 3])[0],
                    pose[i][2],
                )
                + pose[i][:2]
            )
    return np.vstack(W), np.array(list(pose.values()))[:, :2]


class Finder:
    def __init__(self, W, seen, least=3):
        self.lo = W.min(0) - 1
        self.n = np.ceil((W.max(0) + 1 - self.lo) / CELL).astype(int)
        H = np.zeros(self.n, int)
        np.add.at(H, tuple(((W - self.lo) / CELL).astype(int).T), 1)
        D = distance_transform_edt(H < least) * CELL
        self.coarse, self.fine = (
            np.exp(-((D / 0.25) ** 2)).astype(np.float32),
            np.exp(-((D / 0.1) ** 2)).astype(np.float32),
        )  # 1 on a wall, 0 far from any
        g = np.stack(
            np.meshgrid(*[np.arange(a, b, 0.2) for a, b in zip(seen.min(0) - 0.8, seen.max(0) + 0.8)], indexing="ij"),
            -1,
        ).reshape(-1, 2)
        self.grid = g[np.min([np.hypot(*(g - s).T) for s in np.unique(seen.round(), axis=0)], 0) < 1.6]

    def fit(self, F, Q, p):
        c, s = np.cos(p[:, 2])[:, None], np.sin(p[:, 2])[:, None]
        i, j = (
            ((c * Q[:, 0] - s * Q[:, 1] + p[:, :1] - self.lo[0]) / CELL).astype(int),
            ((s * Q[:, 0] + c * Q[:, 1] + p[:, 1:2] - self.lo[1]) / CELL).astype(int),
        )
        return np.where(
            (i >= 0) & (j >= 0) & (i < self.n[0]) & (j < self.n[1]),
            F[i.clip(0, self.n[0] - 1), j.clip(0, self.n[1] - 1)],
            0,
        ).mean(1)

    def find(self, Q):
        """Q: wall points round the robot. Best pose, its fit, and its lead over the best other place."""
        Q = np.random.default_rng(0).permutation(Q)[:400]
        few = Q[:90]
        B = np.vstack(
            [
                np.c_[p, self.fit(self.coarse, few, p)]
                for a in np.arange(0, math.tau, math.radians(6))
                for p in [np.c_[self.grid, np.full(len(self.grid), a)]]
            ]
        )
        keep = []
        for b in B[np.argsort(-B[:, 3])[:4000]]:
            if all(math.hypot(b[0] - k[0], b[1] - k[1]) > 0.5 or abs(turn(b[2] - k[2])) > 0.35 for k in keep):
                keep.append(b)
            if len(keep) == 25:
                break
        out = []
        for b in keep:
            p = b[:3]
            for st in (0.1, 0.05, 0.025):
                for _ in range(3):
                    q = p + STEPS * [st, st, st / 2]
                    p = q[self.fit(self.fine, Q, q).argmax()]
            out.append((*p, self.fit(self.fine, Q, p[None])[0]))
        out = np.array(out)
        best = out[out[:, 3].argmax()]
        other = (np.hypot(*(out[:, :2] - best[:2]).T) > 0.6) | (
            abs((out[:, 2] - best[2] + math.pi) % math.tau - math.pi) > 0.5
        )
        return best[:3], best[3], best[3] - max(out[other, 3], default=0)


def check():
    rng = np.random.default_rng(0)
    line = lambda x0, y0, x1, y1: np.linspace((x0, y0), (x1, y1), int(20 * math.hypot(x1 - x0, y1 - y0)))
    box = [line(0, 0, 14, 0), line(14, 0, 14, 8), line(14, 8, 0, 8), line(0, 8, 0, 0)] + [
        line(2, y, 12, y) for y in (2.5, 5.5)
    ]
    odd = [line(4, 0, 4, 1.5), line(4, 1.5, 6, 1.5), line(9, 6.5, 9, 8), line(12, 2.5, 12, 4.5)]
    seen = np.stack(np.meshgrid(np.arange(1, 14), np.arange(1, 8)), -1).reshape(-1, 2).astype(float)
    for name, W in (
        ("odd", np.vstack(box + odd)),
        ("same", np.vstack(box)),
    ):  # with a few odd things, and a hall that looks the same turned half round
        f = Finder(W, seen, 1)
        got = []
        for g in ((3, 1.2, 0.4), (11, 4, 2.0), (6, 7, -1.0)):
            g = np.array(g)
            k = np.hypot(*(W - g[:2]).T) < 8
            p, fit, lead = f.find(rot(W[k] - g[:2] + rng.normal(0, 0.02, (k.sum(), 2)), -g[2]))
            got.append((math.hypot(*(p[:2] - g[:2])), fit, lead))
        got = np.array(got)
        assert (
            (got[:, 0] < 0.1).all() and (got[:, 1:] > [FIT, LEAD]).all() if name == "odd" else (got[:, 2] < LEAD).all()
        ), (name, got.round(3))
    print("wake ok: found within 10 cm; no answer in a hall that looks the same from both ends")


def main():
    import rclpy, tf2_ros
    from rclpy.time import Time
    from sensor_msgs.msg import PointCloud2
    from sensor_msgs_py import point_cloud2 as pc
    from geometry_msgs.msg import PoseWithCovarianceStamped
    from std_msgs.msg import Bool
    from rtabmap_msgs.msg import Info
    from rclpy.qos import QoSProfile, DurabilityPolicy

    f = Finder(*load(next(a for a in sys.argv[1:] if a.endswith(".db"))))
    rclpy.init(args=sys.argv)
    n = rclpy.create_node("wake")
    buf = tf2_ros.Buffer()
    tf2_ros.TransformListener(buf, n, spin_thread=True)
    pub = n.create_publisher(PoseWithCovarianceStamped, "/initialpose", 1)
    sec = lambda s: s.sec + s.nanosec * 1e-9
    S = []
    last = [None]
    state = n.create_publisher(Bool, "/awake", QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    awake, bad = [False], [0]

    def say(ok, why):
        awake[0], bad[0], last[0] = ok, 0, None
        state.publish(Bool(data=ok))
        print("wake:", why, flush=True)

    def pose(a, b, t=Time()):
        T = buf.lookup_transform(a, b, t).transform
        return np.array([T.translation.x, T.translation.y, 2 * math.atan2(T.rotation.z, T.rotation.w)])

    def lidar(m):
        held[0] = None
        if S and 0 <= sec(m.header.stamp) - S[-1][0] < 1:
            return
        try:
            T = buf.lookup_transform("base_link", m.header.frame_id, Time.from_msg(m.header.stamp)).transform
            o = pose("odom", "base_link", Time.from_msg(m.header.stamp))
        except tf2_ros.TransformException:
            held[0] = m
            return  # a scan is stamped between two position updates: held until the later one is there
        w, x, y, z = T.rotation.w, T.rotation.x, T.rotation.y, T.rotation.z
        A = np.array(
            [
                [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
            ]
        )
        P = walls(pc.read_points_numpy(m, ("x", "y", "z")) @ A.T + [T.translation.x, T.translation.y, T.translation.z])[
            0
        ]
        S.append((sec(m.header.stamp), o, P))
        del S[:-JOIN]
        Q = np.vstack([rot(p, r[2]) + r[:2] for _, k, p in S for r in [rel(o, k)]])
        if len(Q) < 100:
            return
        if awake[0]:  # does what the lidar sees now still fit where the robot believes it is?
            try:
                here = pose("map", "base_link", Time.from_msg(m.header.stamp))
            except tf2_ros.TransformException:
                return
            bad[0] = bad[0] + 1 if len(P) > 30 and f.fit(f.coarse, P, here[None])[0] < LOST else 0
            if bad[0] >= 5:
                S[:-1] = []
                cam[0] = False
                say(False, "LOST: the walls don't fit the position any more, searches the whole map")
            return
        p, fit, lead = f.find(Q)
        if (
            lead <= LEAD and cam[0]
        ):  # look-alike places: takes the one the camera has recognised, if the walls fit there as well as anywhere
            try:
                here = pose("map", "base_link", Time.from_msg(m.header.stamp))
                at, best = f.fit(f.coarse, Q, np.array([here, p]))
            except tf2_ros.TransformException:
                return
            if at > max(LOST, best - LEAD):
                return say(
                    True,
                    f"position confirmed: the camera recognised it, {100 * at:.0f} % of the lidar points fit; the lidar alone could not tell it from another place",
                )
        shift = add(p, rel(o, np.zeros(3)))
        before, last[0] = (
            last[0],
            shift if fit > FIT and lead > LEAD else None,
        )  # shift: map -> odom, the same however the robot has moved since
        if last[0] is None or before is None or not near(add(before, o), p):
            return  # two answers in a row must agree
        try:
            if near(pose("map", "base_link", Time.from_msg(m.header.stamp)), p):
                return say(
                    True,
                    f"position confirmed, {100 * fit:.0f} % of the lidar points fit, the next place {100 * lead:.0f} % fewer",
                )
        except tf2_ros.TransformException:
            pass
        now = add(shift, pose("odom", "base_link"))
        g = PoseWithCovarianceStamped()
        g.header.frame_id, g.header.stamp = "map", n.get_clock().now().to_msg()
        g.pose.pose.position.x, g.pose.pose.position.y = float(now[0]), float(now[1])
        g.pose.pose.orientation.z, g.pose.pose.orientation.w = math.sin(now[2] / 2), math.cos(now[2] / 2)
        g.pose.covariance[0] = g.pose.covariance[7] = g.pose.covariance[35] = 0.01
        pub.publish(g)

    near = lambda a, b: math.hypot(*(a - b)[:2]) < 0.2 and abs(turn(a[2] - b[2])) < 0.1
    cam = [False]
    n.create_subscription(Info, "/info", lambda m: cam.__setitem__(0, cam[0] or m.loop_closure_id > 0), 10)
    n.create_subscription(PointCloud2, "/lidar", lidar, 1)
    held = [None]
    n.create_timer(0.01, lambda: held[0] and lidar(held[0]))
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass


if __name__ == "__main__":
    check() if "check" in sys.argv else main()
