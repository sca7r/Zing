"""Drives the whole stack and scores it against the simulator's truth. Start nav.launch.py first (or use nav/check.sh, which does both).

python3 nav/check_nav.py explore       map mode: explore an unknown hall, so RTAB-Map can build its map
python3 nav/check_nav.py goals 20      localize mode: find yourself, then reach 20 random goals
"""

import math, random, sys, time
import numpy as np, rclpy
from scipy import ndimage
from scipy.sparse import csr_matrix
from scipy.sparse.csgraph import dijkstra
from geometry_msgs.msg import PoseStamped, Twist, PoseWithCovarianceStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from nav2_msgs.msg import SpeedLimit
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from rtabmap_msgs.msg import Info
from std_msgs.msg import Bool, Float64MultiArray
from tf2_ros import Buffer, TransformListener


class Check:
    def __init__(self):
        rclpy.init()
        self.nav = n = BasicNavigator()
        n.set_parameters([rclpy.parameter.Parameter("use_sim_time", value=True)])
        self.truth = self.map = None
        self.buf = Buffer()
        self.tl = TransformListener(self.buf, n)
        self.err = []
        self.slow = n.create_publisher(SpeedLimit, "/speed_limit", 1)
        self.vel = n.create_publisher(Twist, "/cmd_vel", 1)
        self.cap = 0.0
        n.create_subscription(Float64MultiArray, "/truth", lambda m: setattr(self, "truth", m.data), 1)
        n.create_subscription(
            OccupancyGrid,
            "/map",
            lambda m: setattr(self, "map", m),
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )

    def where(self):
        """Pose the robot believes, or None while it isn't localised."""
        try:
            t = self.buf.lookup_transform("map", "base_link", Time()).transform
        except Exception:
            return None
        return t.translation.x, t.translation.y, 2 * math.atan2(t.rotation.z, t.rotation.w)

    def here(self):
        """Pose; while there is none, waits for it. Nothing is sent meanwhile, so the robot stands still."""
        self.wait(self.where, 30, "a position")
        return self.where()

    def note(self):
        p = self.where()
        if p and self.truth:
            self.err.append(
                (
                    math.hypot(p[0] - self.truth[0], p[1] - self.truth[1]),
                    abs(math.degrees(math.remainder(p[2] - self.truth[2], math.tau))),
                )
            )

    def ease(self, x, y):
        """Slow down for the goal. To brake, a balancing robot first rolls ahead to lean back: 43 cm from 0.5 m/s where a car needs 16. The MPC plans like a car and shot 60 cm past."""
        p = self.where()
        cap = min(0.5, max(0.15, 0.45 * math.hypot(p[0] - x, p[1] - y))) if p else 0.5
        if abs(cap - self.cap) > 0.02:
            self.cap = cap
            self.slow.publish(SpeedLimit(percentage=False, speed_limit=cap))

    def taken(self, x, y):
        """Something the navigation won't drive on is closer than half the robot's width: nobody can stand there.
        Judged only from within 1 m: a mark left by somebody who has long gone stays in the map until the cameras see the floor there, and
        in the recordings that took until 1.2 m. From farther away the robot gave up goals that were free."""
        p = self.where()
        if not p or math.hypot(p[0] - x, p[1] - y) > 1:
            return False
        k = self.nav.getGlobalCostmap()
        q = k.metadata
        a = np.argwhere(np.array(k.data).reshape(q.size_y, q.size_x) == 254)
        return (
            len(a) > 0
            and np.hypot(
                q.origin.position.y + (a[:, 0] + 0.5) * q.resolution - y,
                q.origin.position.x + (a[:, 1] + 0.5) * q.resolution - x,
            ).min()
            < 0.25
        )

    def pose(self, x, y, yaw):
        g = PoseStamped()
        g.header.frame_id = "map"
        g.pose.position.x, g.pose.position.y = float(x), float(y)
        g.pose.orientation.z, g.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        return g

    def go(self, x, y, yaw, limit=90, via=()):
        """via: poses to drive through without stopping."""
        g = self.pose(x, y, yaw)
        t0 = time.time()
        now = lambda: self.nav.get_clock().now().nanoseconds * 1e-9
        if not (self.nav.goThroughPoses([self.pose(*p) for p in via] + [g]) if via else self.nav.goToPose(g)):
            return "refused", 0
        look, no = now() - 2, 0
        while (
            rclpy.ok() and not self.nav.isTaskComplete()
        ):  # without ok() it would go on for ever after a stop signal, and eat memory
            self.note()
            self.ease(x, y)
            if now() - look > 2:  # simulated seconds: a slow computer must not make a passer-by look like an obstacle
                look = now()
                no = (
                    no + 1 if self.taken(x, y) else 0
                )  # three times in a row, 4 s: a person walking past is no reason to give up
                if no == 3:
                    self.nav.cancelTask()
                    return "not reachable", time.time() - t0
            if time.time() - t0 > limit:
                self.nav.cancelTask()
                return "too slow", limit
            if self.truth and self.truth[4]:
                return "FELL", 0
        return {TaskResult.SUCCEEDED: "ok"}.get(self.nav.getResult(), "failed"), time.time() - t0

    def wait(self, cond, limit, what):
        t0 = time.time()
        while not cond():
            rclpy.spin_once(self.nav, timeout_sec=0.1)
            if time.time() - t0 > limit:
                sys.exit(f"gave up waiting for {what}")
        return time.time() - t0

    def heading(self):
        """The robot's own (wheels, gyro, lidar): known even while it has no idea where on the map it is."""
        self.wait(lambda: self.buf.can_transform("odom", "base_link", Time()), 30, "a heading")
        r = self.buf.lookup_transform("odom", "base_link", Time()).transform.rotation
        return 2 * math.atan2(r.z, r.w)

    def turn(self, angle, w=0.5, stop=lambda: False, spot=None):
        """Turn on the spot by angle (rad), or until stop(). With spot (x, y) it steers back there while turning: blind, a turn wandered up to 22 cm, and into a wall."""
        pub = self.vel
        c = Twist()
        c.angular.z = math.copysign(w, angle)
        done, last = 0.0, self.heading()
        while abs(done) < abs(angle) and not stop() and not self.truth[4]:
            p = self.where() if spot else None
            c.linear.x = (
                float(np.clip((spot[0] - p[0]) * math.cos(p[2]) + (spot[1] - p[1]) * math.sin(p[2]), -0.15, 0.15))
                if p
                else 0.0
            )
            pub.publish(c)
            rclpy.spin_once(self.nav, timeout_sec=0.05)
            now = self.heading()
            done += math.remainder(now - last, math.tau)
            last = now
        pub.publish(Twist())

    def ways(self):
        """How far the robot can go in each direction (rad from straight ahead: m, up to 2), in Nav2's map of what ALL sensors see around it. The lidar alone looks over ramp edges: it called blocked directions free, always the same one."""
        k = self.nav.getLocalCostmap()
        q = k.metadata
        a = np.array(k.data).reshape(q.size_y, q.size_x)
        t = self.buf.lookup_transform("odom", "base_link", Time()).transform
        yaw = 2 * math.atan2(t.rotation.z, t.rotation.w)
        r = np.arange(0, 2, q.resolution)
        out = {}
        for h in np.arange(-3.1, 3.1, 0.2):
            i, j = (
                (o + r * f(yaw + h) - p) / q.resolution
                for o, p, f in (
                    (t.translation.y, q.origin.position.y, math.sin),
                    (t.translation.x, q.origin.position.x, math.cos),
                )
            )
            hit = a[np.clip(i.astype(int), 0, q.size_y - 1), np.clip(j.astype(int), 0, q.size_x - 1)]
            hit = np.flatnonzero((hit == 253) | (hit == 254))
            out[float(h)] = float(r[hit[0]]) if len(hit) else 2.0
        return out

    def find_self(self, need=3, tries=5):
        """Look round until wake.py has found the place with the lidar, or the camera has recognised it a few times. Nothing after a full turn: drive towards open floor and look again."""
        seen = []
        n = self.nav
        sub = n.create_subscription(Info, "/info", lambda m: seen.append(1) if m.loop_closure_id > 0 else None, 10)
        t0 = time.time()
        told, awake = [], []
        lid = n.create_subscription(PoseWithCovarianceStamped, "/initialpose", lambda m: told.append(time.time()), 10)
        aw = n.create_subscription(
            Bool,
            "/awake",
            lambda m: awake.append(1) if m.data else None,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        enough = lambda: len(seen) >= need or told or awake
        for k in range(tries):
            self.turn(math.tau, 0.4, enough)
            if enough():
                break
            free = self.ways()
            h = max(
                free, key=lambda h: (min(free[h], 1.5), math.cos(h))
            )  # among equally open ones the one straight on, or it would go back and forth
            print(f"    nothing familiar yet: drives towards open floor ({free[h]:.1f} m free)", flush=True)
            self.turn(h)
            if free[h] > 0.6 and n.driveOnHeading(min(free[h] - 0.3, 1.5), 0.25, 12):
                while rclpy.ok() and not n.isTaskComplete():
                    pass
        else:
            sys.exit("gave up: nothing recognised")
        while rclpy.ok() and not awake and time.time() - t0 < 200 and (told and time.time() - told[-1] < 15):
            rclpy.spin_once(n, timeout_sec=0.1)  # stands still until the lidar has confirmed it
        n.destroy_subscription(sub)
        n.destroy_subscription(lid)
        n.destroy_subscription(aw)
        return time.time() - t0

    def blocked(self, shape, C, ox, oy):
        """Map cells the navigation won't drive on. The lidar's map alone misses what only the cameras see: a ramp's side edge."""
        k = self.nav.getGlobalCostmap()
        q = k.metadata
        a = np.array(k.data).reshape(q.size_y, q.size_x) == 254
        i = np.round((oy - q.origin.position.y) / C).astype(int) + np.arange(shape[0])
        j = np.round((ox - q.origin.position.x) / C).astype(int) + np.arange(shape[1])
        ok = np.ix_((i >= 0) & (i < q.size_y), (j >= 0) & (j < q.size_x))
        out = np.zeros(shape, bool)
        out[ok] = a[np.ix_(i[(i >= 0) & (i < q.size_y)], j[(j >= 0) & (j < q.size_x)])]
        return out

    def floor(self, *groups, clear=0.40):
        """For each group of starts: driving distance (m) from the nearest of them to every map cell a robot may stand on, inf elsewhere; and the way between cells and metres. Nothing here knows the hall: only the map. All groups in one call, because the map may grow between two."""
        m = self.map
        C, ox, oy = m.info.resolution, m.info.origin.position.x, m.info.origin.position.y
        g = np.array(m.data).reshape(m.info.height, m.info.width)
        self.gap = ndimage.distance_transform_edt((g == 0) & ~self.blocked(g.shape, C, ox, oy)) * C
        ok = self.gap > clear
        n = -np.ones(g.shape, int)
        n[ok] = np.arange(ok.sum())
        I, J, W = [], [], []
        for a, b in ((0, 1), (1, 0), (1, 1), (1, -1)):
            p = n[: g.shape[0] - a, max(-b, 0) : g.shape[1] - max(b, 0)]
            q = n[a:, max(b, 0) : g.shape[1] + min(b, 0)]
            k = (p >= 0) & (q >= 0)
            I.append(p[k])
            J.append(q[k])
            W.append(np.full(k.sum(), C * math.hypot(a, b)))
        out = [np.full(g.shape, np.inf) for _ in groups]
        cells = np.argwhere(ok)
        at = lambda c: (ox + (c[1] + 0.5) * C, oy + (c[0] + 0.5) * C)
        if len(cells):
            G = csr_matrix((np.concatenate(W), (np.concatenate(I), np.concatenate(J))), shape=(len(cells),) * 2)
            for D, starts in zip(out, groups):
                D[ok] = dijkstra(
                    G,
                    directed=False,
                    indices=[
                        int(np.argmin(np.hypot(ox + (cells[:, 1] + 0.5) * C - x, oy + (cells[:, 0] + 0.5) * C - y)))
                        for x, y in starts
                    ],
                    min_only=True,
                )
        return *out, at

    def explore(self, reach=2.5, limit=1500):
        """Look all the way round, drive to a place more than reach metres of driving away from every place looked from, look again, until there is none. Covers unknown edges and gives the camera a view of every direction everywhere."""
        looks, t0 = [], time.time()
        spot = None
        while time.time() - t0 < limit and not self.truth[4]:
            p = self.here()
            self.turn(math.tau, spot=spot if spot and math.hypot(p[0] - spot[0], p[1] - spot[1]) < 0.3 else p[:2])
            [rclpy.spin_once(self.nav, timeout_sec=0.1) for _ in range(20)]
            p = self.here()
            looks.append(p[:2])
            self.note()
            D, far, at = self.floor([p[:2]], looks)
            todo = np.isfinite(D) & (far > reach)
            area = todo.sum() * self.map.info.resolution**2
            print(
                f"look {len(looks):2d} at ({p[0]:5.1f}, {p[1]:5.1f}), {self.err[-1][0] * 100:3.0f} cm off; floor in reach {np.isfinite(D).sum() * self.map.info.resolution**2:4.0f} m2, still to look at {area:4.1f} m2, collisions {self.truth[3]:.0f}",
                flush=True,
            )
            while area > 0.3 and not self.truth[4]:  # nearest new floor, and there the spot with most room
                c = np.argwhere(todo & (D < D[todo].min() + 1.5))
                x, y = at(c[np.argmax(np.minimum(self.gap[tuple(c.T)], 1) + 0.1 * D[tuple(c.T)])])
                r, t = self.go(x, y, math.atan2(y - p[1], x - p[0]))
                spot = x, y
                if r == "ok" or math.dist(self.here()[:2], (x, y)) < 0.6:
                    break
                print(f"    could not get to ({x:.1f}, {y:.1f}): {r}", flush=True)
                looks.append((x, y))
                time.sleep(2)
                p = self.here()
                D, far, at = self.floor([p[:2]], looks)
                todo = np.isfinite(D) & (far > reach)
                area = todo.sum() * self.map.info.resolution**2
            else:
                return len(looks), time.time() - t0
        return len(looks), time.time() - t0

    def free(self):  # a random place with room to stand, anywhere the robot can get to (through a door too)
        D, at = self.floor([self.here()[:2]])
        c = np.argwhere(np.isfinite(D) & (self.gap > 0.5))
        return *at(random.choice(c)), random.uniform(-math.pi, math.pi)


if __name__ == "__main__":
    c = Check()
    mode = sys.argv[1]
    random.seed(3)
    done = 0
    print(f"stack ready after {c.wait(lambda: c.truth and c.map and c.where(), 90, 'map, position and truth'):.0f} s")
    c.nav._waitForNodeToActivate("bt_navigator")
    if mode == "goals":  # started somewhere the robot wasn't told about: turn until it recognises the place
        c.note()
        print(f"first guess: {c.err[-1][0]:.2f} m, {c.err[-1][1]:.0f} deg off")
        t = c.find_self()
        c.note()
        print(
            f"recognised the place after {t:.0f} s: {c.err[-1][0] * 100:.0f} cm, {c.err[-1][1]:.1f} deg off", flush=True
        )
        c.err.clear()
    hits0 = c.truth[3]
    if mode == "explore":
        n, t = c.explore()
        print(f"explored in {t:.0f} s with {n} looks round")
    todo = [c.free() for _ in range(int(sys.argv[2]))]
    for k, g in enumerate(todo):
        far = math.hypot(c.truth[0] - g[0], c.truth[1] - g[1])
        r, t = c.go(*g)
        if r == "failed":
            time.sleep(2)
            r, t2 = c.go(*g)
            t += t2
            print("    asked twice: the plan failed while the map was changing")
        miss = math.hypot(c.truth[0] - g[0], c.truth[1] - g[1])
        r = "WRONG PLACE" if r == "ok" and miss > 0.5 else r
        done += (
            r == "ok"
        )  # Nav2 only knows where the robot believes it is: with a bent map it reported 4 of 4 from 5 m away
        print(
            f"{k + 1:2d}. ({g[0]:5.2f}, {g[1]:5.2f}): {r:8s} {far:4.1f} m away, {t:4.0f} s, stopped {miss * 100:3.0f} cm from the goal, collisions so far {c.truth[3] - hits0:.0f}",
            flush=True,
        )
        if c.truth[4]:
            break
    e = np.array(c.err)
    print(
        f"{done}/{len(todo)} goals, {c.truth[3] - hits0:.0f} collisions, fell: {'YES' if c.truth[4] else 'no'}\nposition error against truth: median {np.median(e[:, 0]) * 100:.1f} cm / {np.median(e[:, 1]):.1f} deg, 95 % {np.percentile(e[:, 0], 95) * 100:.1f} cm / {np.percentile(e[:, 1], 95):.1f} deg, worst {e[:, 0].max() * 100:.1f} cm"
    )
    m = c.map
    print(
        f"map {m.info.width * m.info.resolution:.1f} x {m.info.height * m.info.resolution:.1f} m, {100 * np.mean(np.array(m.data) >= 0):.0f} % known"
    )
    sys.exit(done < len(todo) or c.truth[3] > hits0 or bool(c.truth[4]))
