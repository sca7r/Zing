"""Sensor fusion for the robot's own motion: wheels + gyro predict, the lidar corrects, a Kalman filter weighs them.  /wheel_odom + /lidar -> /odom and the transform odom -> base_link.
Each scan is matched against all scans taken within NEAR metres, however long ago. With only the last 25, one look round pushed the rest out, and small heading errors added up: 28 cm off after 60 m instead of 9. State: x, y, yaw, gyro offset. Recognised places come later, in RTAB-Map (map -> odom).
Test on a recorded drive, without recognised places:  ego.py replay <rtabmap.db> [truth.npy]      (needs <rtabmap.db>.wheels.npy, which this node writes beside a new map. Recordings without it: only those from before this node existed, 22 Dec 2026)
Not called fuse.py: that is Mingle's filter for the partner, and sim_node.py loads it by name."""

import math, sys, collections, numpy as np, os
from scipy.spatial import cKDTree

MOST, NEAR, EVERY = (
    12,
    8.0,
    1.0,
)  # scans kept per place (half a metre), so the memory grows with the hall and not with time; how close they must be to count, m; seconds between matches (the rate of the recorded drives it was tested on; wheels + gyro are good to millimetres in between)
SURE = (
    0.01,
    math.radians(0.3),
)  # how exact one step between two places on the map is (m, rad), told to RTAB-Map, which refuses a recognised place that doesn't fit. Measured on 3 drives: 0.4 cm and 0.06 deg; the rest is margin for a real floor. With 3 cm and 1.8 deg it believed a look-alike place 5.7 m away and bent the whole map
turn = lambda a: math.remainder(a, math.tau)


def rel(p, q):
    d, s, c = q - p, math.sin(p[2]), math.cos(p[2])
    return np.array([c * d[0] + s * d[1], -s * d[0] + c * d[1], turn(d[2])])


def add(p, r):
    s, c = math.sin(p[2]), math.cos(p[2])
    return np.array([p[0] + c * r[0] - s * r[1], p[1] + s * r[0] + c * r[1], p[2] + r[2]])


def rot(P, a):
    c, s = math.cos(a), math.sin(a)
    return P @ np.array([[c, s], [-s, c]])


def walls(P):
    """Upright surfaces in a levelled scan: points (n, 2) and their normals."""
    P = P[(P[:, 2] > 0.2) & (P[:, 2] < 1.8) & (np.hypot(P[:, 0], P[:, 1]) < 12)][:, :2]
    if len(P) < 60:
        return np.empty((0, 2)), np.empty((0, 2))
    P = P[np.unique(np.floor(P / 0.08).astype(int), axis=0, return_index=True)[1]]
    if len(P) < 60:
        return np.empty((0, 2)), np.empty((0, 2))
    d, j = cKDTree(P).query(P, k=6)
    Q = P[j] - P[j].mean(1, keepdims=True)
    w, V = np.linalg.eigh(np.einsum("nki,nkj->nij", Q, Q))
    ok = (d[:, -1] < 0.35) & (w[:, 0] < 0.1 * w[:, 1])
    return P[ok], V[ok, :, 0]


class Fuse:
    def __init__(self, pose, t, raw):
        self.x, self.C = np.r_[pose, 0.0], np.diag([1e-6, 1e-6, 1e-6, 0.003**2])
        self.t, self.raw, self.keep, self.rejected, self.row = t, raw, [], 0, []

    def now(self, t, raw):
        """Pose at time t from the last corrected one and the wheels + gyro since."""
        r = rel(self.raw, raw)
        r[2] -= self.x[3] * (t - self.t)
        return add(self.x[:3], r)

    def scan(self, t, raw, P, n):
        h = t - self.t
        r = rel(self.raw, raw)
        r[2] -= self.x[3] * h
        s, c = math.sin(self.x[2]), math.cos(self.x[2])
        F = np.eye(4)
        F[0, 2], F[1, 2], F[2, 3] = -(s * r[0] + c * r[1]), c * r[0] - s * r[1], -h
        self.x[:3] = add(self.x[:3], r)
        self.C = F @ self.C @ F.T + np.diag(
            [(0.003 + 0.01 * math.hypot(*r[:2])) ** 2] * 2 + [0.001**2 * h + (0.002 * abs(r[2])) ** 2, 1e-10 * h]
        )
        self.t, self.raw = t, raw
        m = self.match(P, n) if self.keep else None
        good = True  # may this scan join the map? Not while the lidar contradicts the wheels
        if m:
            y = m[0] - self.x[:3]
            y[2] = turn(y[2])
            S = self.C[:3, :3] + m[1] + np.diag([0.004**2, 0.004**2, 0.001**2])
            if y @ np.linalg.solve(S, y) < 25:
                K = self.C[:, :3] @ np.linalg.inv(S)
                self.x = self.x + K @ y
                self.C = self.C - K @ self.C[:3]
                self.row = []  # 5 sigma: a jump is not believed
            else:
                self.rejected += 1
                self.row = self.row[-2:] + [y]
                good = False
                if len(self.row) == 3 and (np.ptp(self.row, axis=0) < [0.05, 0.05, 0.03]).all():
                    self.x[:3] += y
                    self.C[:3, :3] += np.diag(y**2)
                    self.row, good = [], True  # three in a row that say the same: then it was the wheels that slipped
        if (
            good
            and len(P)
            and (
                not self.keep
                or math.hypot(*(self.keep[-1][2] - self.x[:2])) > 0.25
                or abs(turn(self.keep[-1][3] - self.x[2])) > 0.4
            )
        ):
            self.keep.append((rot(P, self.x[2]) + self.x[:2], rot(n, self.x[2]), self.x[:2].copy(), self.x[2]))
            here = [i for i, k in enumerate(self.keep) if math.hypot(*(k[2] - self.x[:2])) < 0.5]
            if len(here) > MOST:
                del self.keep[here[0]]  # the oldest here, so that a changed hall is learned

    def match(self, P, n):
        """Point to line against the local map. Returns the pose and its covariance, or None with too little to go by."""
        near = [k for k in self.keep if math.hypot(*(k[2] - self.x[:2])) < NEAR] or self.keep[-1:]
        M, N = np.vstack([k[0] for k in near]), np.vstack([k[1] for k in near])
        tree = cKDTree(M)
        p = self.x[:3].copy()
        for it in range(12):
            W = rot(P, p[2]) + p[:2]
            d, j = tree.query(W, distance_upper_bound=0.4 if it < 3 else 0.15)
            g = np.isfinite(d)
            q, j, nn = W[g], j[g], rot(n[g], p[2])
            same = abs((nn * N[j]).sum(1)) > 0.8
            q, j = q[same], j[same]
            if len(q) < 60:
                return None
            m = N[j]
            e = ((q - M[j]) * m).sum(1)
            a = q - p[:2]
            J = np.column_stack([m, a[:, 0] * m[:, 1] - a[:, 1] * m[:, 0]])
            w = 1 / (1 + (e / 0.03) ** 2)
            H = (J * w[:, None]).T @ J + 1e-3 * np.eye(3)
            dx = -np.linalg.solve(H, (J * w[:, None]).T @ e)
            p += dx
            if abs(dx).max() < 1e-4:
                break
        return p, np.linalg.inv(H) * 0.06**2


def replay(db, truth=None):
    import sqlite3, struct, zlib, time

    c = sqlite3.connect(f"file:{db}?mode=ro", uri=True)
    f = None
    E, T = [], []
    pose = lambda b: (lambda m: np.array([m[3], m[7], math.atan2(m[4], m[0])]))(struct.unpack("12f", b))
    if truth:
        a = np.load(truth)
        cut = np.where(np.diff(a[:, 1]) < -1)[0]
        a = a[: cut[0] + 1] if len(cut) else a
        a = a[np.unique(a[:, 1], return_index=True)[1]]
        yaw = np.unwrap(a[:, 4])
        ref = lambda i, t: (
            np.array([np.interp(t, a[:, 1], y) for y in (a[:, 2], a[:, 3], yaw)]) if a[0, 1] < t < a[-1, 1] else None
        )
    else:
        o, p = c.execute("select opt_ids, opt_poses from Admin").fetchone()
        G = dict(
            zip(
                np.frombuffer(zlib.decompress(o[:-12]), np.int32).tolist(),
                (pose(x.tobytes()) for x in np.frombuffer(zlib.decompress(p[:-12]), np.float32).reshape(-1, 12)),
            )
        )
        ref = lambda i, t: G.get(i)
    w = db + ".wheels.npy"
    w = np.load(w) if os.path.exists(w) else None
    raw = (
        (lambda t, o: np.array([np.interp(t, w[:, 0], y) for y in (w[:, 1], w[:, 2], np.unwrap(w[:, 3]))]))
        if w is not None
        else lambda t, o: pose(o)
    )
    for i, t, o, sc, inf in c.execute(
        "select n.id, n.stamp, n.pose, d.scan, d.scan_info from Node n join Data d on d.id = n.id where d.scan is not null order by n.id"
    ):
        M = np.frombuffer(inf, np.float32)[-12:].reshape(3, 4)
        g = ref(i, t)
        if f is None and g is None:
            continue
        t0 = time.time()
        P, n = walls(np.frombuffer(zlib.decompress(sc[:-12]), np.float32).reshape(-1, 3) @ M[:, :3].T + M[:, 3])
        f = f or Fuse(g, t, raw(t, o))
        f.scan(t, raw(t, o), P, n)
        T.append(time.time() - t0)
        if g is not None:
            E.append((100 * math.hypot(*(f.x[:2] - g[:2])), abs(math.degrees(turn(f.x[2] - g[2])))))
    E = np.array(E)
    q = np.percentile(E[:, 0], [50, 95, 100])
    print(
        f"{db.split('/')[-1]} against {'the truth' if truth else 'the finished map'}: {len(E)} scans, position median {q[0]:.1f}, 95 % {q[1]:.1f}, worst {q[2]:.1f} cm, heading worst {E[:, 1].max():.1f} deg, rejected {f.rejected}, gyro offset {f.x[3]:.5f} rad/s, {1000 * np.mean(T):.0f} ms a scan, worst {1000 * max(T):.0f}"
    )


def check():
    """A drive round a room with noisy walls; the wheels slip 25 cm on the way. Then readings that contradict each other."""
    rng = np.random.default_rng(0)
    a = np.arange(-3, 3, 0.08)
    b = np.arange(-2, 2, 0.08)
    W = np.vstack(
        [
            np.c_[a, 0 * a - 2],
            np.c_[a, 0 * a + 2],
            np.c_[0 * b - 3, b],
            np.c_[0 * b + 3, b],
            np.c_[0 * b[:12] + 1, b[:12]],
        ]
    )
    N = np.vstack([np.tile([0, 1.0], (2 * len(a), 1)), np.tile([1.0, 0], (2 * len(b) + 12, 1))])
    slip = np.zeros(3)
    f = None
    E = []
    for t in range(60):
        g = np.array([-1.5 + 0.04 * t, 0.3 * math.sin(t / 8), 0.02 * t])
        slip = np.array([0.25, 0, 0]) if t >= 30 else slip
        raw = g + slip
        P = rot(W - g[:2] + rng.normal(0, 0.01, W.shape), -g[2])
        f = f or Fuse(g, t, raw)
        f.scan(float(t), raw, P, rot(N, -g[2]))
        E.append(math.hypot(*(f.x[:2] - g[:2])))
    assert max(E[:30]) < 0.03 and E[30] > 0.2 and max(E[34:]) < 0.03, np.round(E, 3)
    for ys, end in (((0.4, -0.4, 0.4), 0), ((0.2, -0.3, 0.4), 0), ((0.4, -0.4, 0), 0), ((0.4, 0.4, 0.4), 0.4)):
        f = Fuse(np.zeros(3), 0.0, np.zeros(3))
        f.keep = [0]
        it = iter(ys)
        f.match = lambda P, n: (np.array([0, next(it), 0.0]), np.eye(3) * 1e-5)
        [f.scan(k + 1.0, np.zeros(3), W[:0], W[:0]) for k in range(3)]
        assert abs(f.x[1] - end) < 0.01, (ys, f.x)
    q = np.arange(0, 40, 0.1)
    p = np.arange(-1.5, -0.7, 0.05)
    W = np.vstack([np.c_[q, 0 * q - 1.5], np.c_[q, 0 * q + 1.5]] + [np.c_[0 * p + x, p] for x in range(0, 41, 3)])
    N = np.vstack([np.tile([0, 1.0], (2 * len(q), 1)), np.tile([1.0, 0], (len(W) - 2 * len(q), 1))])
    f = None
    t = 0
    spots = {}
    for x in (
        [*range(4, 37), *range(36, 3, -1)] * 2
    ):  # along an aisle and back, twice, looking round every 4 m; at the far end 10 cm of drift, which the scans made on the way out must take away again
        for y in np.arange(0, math.tau, 0.45) if x % 4 == 0 else [0.0]:
            g = np.array([x, 0, y])
            t += 1
            k = np.hypot(*(W - g[:2]).T) < 7
            f = f or Fuse(g, t, g)
            f.scan(float(t), g, rot(W[k] - g[:2] + rng.normal(0, 0.015, (k.sum(), 2)), -y), rot(N[k], -y))
        if x == 36 and "far" not in spots:
            spots["far"] = 1
            f.x[1] += 0.1
            f.keep = [(a + [0, 0.1], b, c + [0, 0.1], d) if c[0] > 28 else (a, b, c, d) for a, b, c, d in f.keep]
        if x == 4:
            spots["home"] = abs(f.x[1])
    most = max(sum(math.hypot(*(k[2] - o[2])) < 0.25 for k in f.keep) for o in f.keep)
    assert spots["home"] < 0.03 and most <= MOST, (spots, most)
    print(
        f"ego ok: 10 cm of drift gone when back at the start ({100 * spots['home']:.1f} cm left), at most {most} scans kept per place; 25 cm slip corrected, worst after that {100 * max(E[34:]):.1f} cm; three readings that disagree move nothing"
    )


def main():
    import rclpy, tf2_ros
    from rclpy.time import Time
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import PointCloud2
    from sensor_msgs_py import point_cloud2 as pc
    from geometry_msgs.msg import TransformStamped

    save = next(
        (a for a in sys.argv[1:] if a.endswith(".db")), None
    )  # building a map: the raw wheels are saved beside it, for replay
    rclpy.init(args=sys.argv)
    n = rclpy.create_node("fuse")
    buf = tf2_ros.Buffer()
    tf2_ros.TransformListener(buf, n)
    br = tf2_ros.TransformBroadcaster(n)
    pub = n.create_publisher(Odometry, "/odom", 5)
    raw = collections.deque(maxlen=100)
    wheels = []
    st = [None]
    held = [None]
    sec = lambda s: s.sec + s.nanosec * 1e-9

    def odom(m):
        o = m.pose.pose
        t = sec(m.header.stamp)
        r = np.array([o.position.x, o.position.y, 2 * math.atan2(o.orientation.z, o.orientation.w)])
        raw.append((t, r))
        save and wheels.append((t, *r))
        st[0] = st[0] or Fuse(r, t, r)
        x, y, a = st[0].now(t, r)
        o.position.x, o.position.y, o.orientation.z, o.orientation.w = (
            float(x),
            float(y),
            math.sin(a / 2),
            math.cos(a / 2),
        )
        m.twist.twist.angular.z -= float(st[0].x[3])
        pub.publish(m)
        for c in (m.pose.covariance, m.twist.covariance):
            c[0] = c[7] = SURE[0] ** 2 if not st[0].row else 0.1
            c[35] = (
                SURE[1] ** 2 if not st[0].row else 0.1
            )  # while the lidar contradicts the wheels: hardly to be trusted
        T = TransformStamped()
        T.header = m.header
        T.child_frame_id = m.child_frame_id
        T.transform.translation.x, T.transform.translation.y = float(x), float(y)
        T.transform.rotation = o.orientation
        br.sendTransform(T)
        if held[0]:
            lidar(held[0])

    def lidar(m):
        """A scan is stamped between two position updates: it is held until the later one is there."""
        t = sec(m.header.stamp)
        f = st[0]
        held[0] = None
        if f is None or t - f.t < EVERY - 0.01:
            return
        held[0] = m
        try:
            T = buf.lookup_transform(
                "base_link", m.header.frame_id, Time.from_msg(m.header.stamp)
            ).transform  # levels the scan with the IMU
        except tf2_ros.TransformException:
            return
        b = [x for x in raw if x[0] >= t]
        a = [x for x in raw if x[0] <= t]
        if not a or not b:
            return
        held[0] = None
        (ta, ra), (tb, rb) = a[-1], b[0]
        r = add(ra, rel(ra, rb) * ((t - ta) / (tb - ta) if tb > ta else 0))
        w, x, y, z = T.rotation.w, T.rotation.x, T.rotation.y, T.rotation.z
        R = np.array(
            [
                [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
            ]
        )
        f.scan(
            t,
            r,
            *walls(
                pc.read_points_numpy(m, ("x", "y", "z")) @ R.T + [T.translation.x, T.translation.y, T.translation.z]
            ),
        )

    n.create_subscription(Odometry, "/wheel_odom", odom, 10)
    n.create_subscription(PointCloud2, "/lidar", lidar, 1)
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    if save:
        np.save(save + ".wheels.npy", np.array(wheels))


if __name__ == "__main__":
    check() if "check" in sys.argv else replay(*sys.argv[2:4]) if sys.argv[1:2] == ["replay"] else main()
