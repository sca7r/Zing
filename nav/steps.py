"""Sees steps in the floor, up and down, that wheels can't take: /points_front, _front_R, _rear -> /steps_front, _front_R, _rear.

A height limit can't tell a ramp from its side edge: both are under 12 cm. So the floor is judged by shape. The points become a map of
floor heights, 5 cm cells, and every cell is compared with its neighbours: a slope changes little from cell to cell, a step a lot.
Edges are remembered in map coordinates and sent out again twice a second (/edges): Nav2 wipes its own map when a plan fails.
Zing rolls over 2 cm and falls over 3 cm at 0.5 m/s. No balance controller can save that: the blocked wheel slips on the edge.
"""

import math, sys
import numpy as np
from scipy import ndimage

C, REACH = (
    0.05,
    1.6,
)  # cell, how far to look, m: Zing needs 0.45 m to stop, and beyond this the points lie too far apart
STEP, SLOPE = (
    0.015,
    math.tan(math.radians(6)),
)  # a cell may differ from its neighbours by STEP plus SLOPE times their distance. Ramps are 4.7 deg at most (1:12)
PLUS = ndimage.generate_binary_structure(2, 1)


def steps(p, flat=False):
    """p: points (x, y, z), robot in the origin, z up. Returns the points of the floor's step edges; flat: also the cells seen to be no edge."""
    p = p[(np.hypot(p[:, 0], p[:, 1]) < REACH) & (abs(p[:, 2]) < 0.3)]
    n = int(2 * REACH / C) + 1
    if len(p) < 50:
        return (np.empty((0, 3)),) * 2 if flat else np.empty((0, 3))
    k = np.ravel_multi_index(((p[:, :2] + REACH) / C).astype(int).T, (n, n))
    many = np.bincount(k, minlength=n * n).reshape(n, n)
    h = (np.bincount(k, p[:, 2], n * n) / np.maximum(many.ravel(), 1)).reshape(n, n)
    far, (i, j) = ndimage.distance_transform_edt(many == 0, return_indices=True)
    h = h[i, j]
    near = far <= 3  # a drop hides the floor behind it: compare across gaps up to 0.3 m
    hi, lo = (
        ndimage.maximum_filter(np.where(near, h, -9), footprint=PLUS),
        ndimage.minimum_filter(np.where(near, h, 9), footprint=PLUS),
    )
    edge = near & (hi - lo > STEP + SLOPE * C * (2 + 2 * far))
    at = lambda k: np.stack([(k[0] + 0.5) * C - REACH, (k[1] + 0.5) * C - REACH, h[k]], 1)
    e = at(np.nonzero(edge))
    return (e, at(np.nonzero((many > 0) & ~ndimage.binary_dilation(edge, iterations=2)))) if flat else e


def lasting(p, edge):
    """The edges worth remembering: not those at the foot of something taller than 12 cm. The obstacle layer sees that by itself and forgets it
    when it moves on. The wheels of the other robot and people's feet stayed here as edges, and then no way led to places that were free."""
    cell = lambda q: np.floor((q[:, :2] + 2 * REACH) / C).astype(int)
    tall = p[(p[:, 2] > 0.12) & (p[:, 2] < 1.2) & (np.hypot(p[:, 0], p[:, 1]) < REACH + 0.3)]
    if not len(edge) or not len(tall):
        return edge
    foot = np.zeros((int(4 * REACH / C) + 1,) * 2, bool)
    foot[tuple(cell(tall).T)] = True
    foot = ndimage.binary_dilation(foot, iterations=4)  # 20 cm: wheels and feet stick out from under the body
    return edge[~foot[tuple(cell(edge).T)]]


class Memory:
    """Edges in map coordinates. Two sightings make an edge, ten more sightings of flat floor than of the edge remove it.
    Each belongs to the SLAM keyframe that was the newest when it was seen, and moves with it when the map is corrected."""

    def __init__(self):
        self.n, self.at, self.key, self.o = (
            {},
            {},
            {},
            None,
        )  # cell: votes; cell: (keyframe, exact x, y); keyframe: its pose

    def jump(self, o, r):
        """Only with a finished map. o: odom's origin in the map (x, y, yaw); r: the robot in odom (x, y). When the robot recognises where it is, o leaps: what it noted before lies in the wrong place.
        The leap counts where the robot is: a small turn about a far origin moves the origin by metres and the robot by nothing."""
        if self.o:
            (x, y, a), (u, v, b) = self.o, o
            q = lambda x, y, a: (
                x + math.cos(a) * r[0] - math.sin(a) * r[1],
                y + math.sin(a) * r[0] + math.cos(a) * r[1],
            )
            if math.dist(q(x, y, a), q(u, v, b)) + REACH * abs(math.remainder(b - a, math.tau)) > 0.5:
                self.n, self.at = {}, {}
        self.o = o

    def graph(self, key):
        """key: {keyframe: (x, y, yaw)} of the corrected map."""
        old, self.key = self.key, key
        if not old or not key:
            return
        if all(
            k in key
            and math.dist(key[k][:2], p[:2]) < 0.003
            and abs(math.remainder(key[k][2] - p[2], math.tau)) < 0.001
            for k, p in old.items()
        ):
            self.key = {**key, **old}
            return  # nothing moved. Keeps the old poses, so that small shifts add up and count
        ids = np.array(sorted(key))
        n, at, D = {}, {}, {}
        for c, (k, x, y) in self.at.items():
            if k is None:
                k = min(old)  # seen before the first map
            if k not in key:
                common = ids[np.isin(ids, list(old))]
                k = (
                    int(common[abs(common - k).argmin()]) if len(common) else None
                )  # dropped from the map: its nearest neighbour takes over
            if k is not None and k in old:
                if k not in D:
                    (a, b, s), (u, v, w) = old[k], key[k]
                    D[k] = a, b, u, v, math.cos(w - s), math.sin(w - s)
                a, b, u, v, C_, S_ = D[k]
                x, y = u + C_ * (x - a) - S_ * (y - b), v + S_ * (x - a) + C_ * (y - b)
            c2 = math.floor(x / C), math.floor(y / C)
            if self.n[c] > n.get(c2, 0):
                n[c2], at[c2] = self.n[c], (k, x, y)
        self.n, self.at = n, at

    def add(self, edge, flat):
        for k in set(map(tuple, np.floor(edge[:, :2] / C).astype(int))):
            self.n[k] = min(self.n.get(k, 0) + 1, 10)
            self.at.setdefault(k, (max(self.key, default=None), (k[0] + 0.5) * C, (k[1] + 0.5) * C))
        for k in set(map(tuple, np.floor(flat[:, :2] / C).astype(int))) & self.n.keys():
            self.n[k] -= 1
            if self.n[k] <= 0:
                del self.n[k], self.at[k]

    def points(self):
        return np.array(
            [((i + 0.5) * C, (j + 0.5) * C, 0.1) for (i, j), v in self.n.items() if v > 1], np.float32
        ).reshape(-1, 3)


def check():
    """Floor with a ramp (0.082 rise per m) ahead on the left, its side edge at y = 0, and a 9 cm drop 1.2 m ahead on the right."""
    x, y = np.meshgrid(np.arange(0.3, 1.5, 0.02), np.arange(-0.8, 0.8, 0.02))
    z = np.where(y > 0, 0.082 * np.clip(x - 0.4, 0, None), np.where(x > 1.2, -0.09, 0))
    s = steps(np.stack([x, y, z + np.random.default_rng(0).normal(0, 0.003, x.shape)], -1).reshape(-1, 3))
    side, drop = abs(s[:, 1]) < 0.08, abs(s[:, 0] - 1.2) < 0.08
    assert side.sum() > 10 and drop.sum() > 10 and (side | drop).all(), s
    assert len(steps(np.stack([x, y, 0 * z + 0.14 * x], -1).reshape(-1, 3))) == 0
    floor = np.stack([x, y, z], -1).reshape(-1, 3)
    e, f = steps(floor, True)
    assert len(lasting(floor, e)) == len(e), "ramp and drop are remembered"
    flat, h = np.stack([x, y, 0 * z], -1).reshape(-1, 3), np.arange(0, 0.6, 0.01)
    leg = np.concatenate([np.stack([0 * h + 1.0, 0 * h + g, h], -1) for g in np.arange(-0.05, 0.05, 0.01)])
    seen = np.concatenate([flat, leg])
    assert len(steps(seen)) and not len(lasting(seen, steps(seen))), "a leg on flat floor: seen, but not remembered"
    curb = np.concatenate([flat, leg * [1, 1, 0.1]])
    assert len(steps(curb)) and len(lasting(curb, steps(curb))) == len(steps(curb)), "6 cm high: the lidar misses it"
    M = Memory()
    M.add(e, f)
    assert not len(M.points())
    [M.add(e, f) for _ in range(9)]
    n = len(M.points())
    assert n > 20
    M.add(e[:0], f)
    assert len(M.points()) == n
    [M.add(e[:0], e) for _ in range(10)]
    assert not len(M.points())
    M = Memory()
    M.graph({1: (0, 0, 0), 2: (5, 0, 0)})
    [M.add(np.array([[6.0, 1.0, 0]]), f[:0]) for _ in range(3)]
    M.graph({1: (0, 0, 0), 2: (5, 0.2, 0)})
    assert np.allclose(M.points()[0, :2], (6, 1.2), atol=0.06)
    M.graph({1: (0, 0, 0), 2: (5, 0.2, math.pi / 2)})
    assert np.allclose(M.points()[0, :2], (4, 1.2), atol=0.06)
    M.graph({1: (0.3, 0, 0)})
    assert np.allclose(M.points()[0, :2], (4.3, 1.2), atol=0.06)
    M = Memory()
    [M.add(np.array([[6.0, 1.0, 0]]), f[:0]) for _ in range(3)]
    M.graph({1: (0, 0, 0)})
    M.graph({1: (0, 0.2, 0)})
    assert np.allclose(M.points()[0, :2], (6, 1.2), atol=0.06)
    far = lambda a: (17 - 17 * math.cos(a), -17 * math.sin(a), a)
    M.jump((0, 0, 0), (17, 0))
    M.jump(far(math.radians(2)), (17, 0))
    assert len(M.points()), "a robot far from its start turned by 2 deg: keep"
    M.jump((0, 0, 0), (17, 0))
    M.jump((0.2, 0, 0), (17, 0))
    assert len(M.points())
    M.jump((3, 0, 0), (17, 0))
    assert not len(M.points())
    M = Memory()
    M.graph({1: (0, 0, 0)})
    [M.add(np.array([[1.0, 1.0, 0]]), f[:0]) for _ in range(3)]
    [M.graph({1: (0.002 * k, 0, 0)}) for k in range(1, 101)]
    assert np.allclose(M.points()[0, :2], (1.2, 1), atol=0.06), "many small shifts"
    print("steps ok")  # and an 8 deg slope is no step


def main():
    import rclpy
    from rclpy.time import Time
    from sensor_msgs.msg import PointCloud2
    from sensor_msgs_py import point_cloud2 as pc
    from std_msgs.msg import Header
    from rtabmap_msgs.msg import MapGraph
    from tf2_ros import Buffer, TransformException, TransformListener

    rclpy.init()
    n = rclpy.create_node("steps")
    M = Memory()
    tf = Buffer()
    TransformListener(tf, n)

    def see(out, c):
        try:
            t = tf.lookup_transform(
                "base_link", c.header.frame_id, Time.from_msg(c.header.stamp)
            ).transform  # includes the lean the IMU measured at that moment
        except TransformException:
            try:
                t = tf.lookup_transform("base_link", c.header.frame_id, Time()).transform
            except TransformException:
                return
        q = t.rotation
        w, x, y, z = q.w, q.x, q.y, q.z
        Rm = np.array(
            [
                [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
            ]
        )
        p = pc.read_points_numpy(c, ("x", "y", "z")) @ Rm.T + [t.translation.x, t.translation.y, t.translation.z]
        e, f = steps(p, True)
        out.publish(
            pc.create_cloud_xyz32(Header(stamp=c.header.stamp, frame_id="base_link"), e.astype(np.float32))
        )  # an empty one too: it says "nothing here any more"
        try:
            if "localize" in sys.argv:
                o, r = (tf.lookup_transform(*k, Time()).transform for k in (("map", "odom"), ("odom", "base_link")))
                M.jump(
                    (o.translation.x, o.translation.y, 2 * math.atan2(o.rotation.z, o.rotation.w)),
                    (r.translation.x, r.translation.y),
                )
            t = tf.lookup_transform_full(
                "map", Time(), "base_link", Time.from_msg(c.header.stamp), "odom"
            ).transform  # where the robot was when the picture was taken, in the map of now
        except TransformException:
            return  # not localised yet
        a = 2 * math.atan2(t.rotation.z, t.rotation.w)
        Rz = np.array([[math.cos(a), math.sin(a)], [-math.sin(a), math.cos(a)]])
        f = f[np.hypot(f[:, 0], f[:, 1]) > 0.4]
        M.add(*(q[:, :2] @ Rz + [t.translation.x, t.translation.y] for q in (lasting(p, e), f)))

    n.create_subscription(
        MapGraph,
        "/mapGraph",
        lambda g: M.graph(
            {
                k: (p.position.x, p.position.y, 2 * math.atan2(p.orientation.z, p.orientation.w))
                for k, p in zip(g.poses_id, g.poses)
            }
        ),
        5,
    )
    all_ = n.create_publisher(PointCloud2, "/edges", 5)
    n.create_timer(
        0.5,
        lambda: all_.publish(
            pc.create_cloud_xyz32(Header(stamp=n.get_clock().now().to_msg(), frame_id="map"), M.points())
        ),
    )
    for k in ("front", "front_R", "rear"):
        out = n.create_publisher(PointCloud2, f"/steps_{k}", 5)
        n.create_subscription(PointCloud2, f"/points_{k}", lambda c, out=out: see(out, c), 2)
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass


if __name__ == "__main__":
    check() if "check" in sys.argv else main()
