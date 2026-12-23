"""Records what the running stack says, for the film and the web demo: camera, visual words, loop closures, map, plan, costmap, commands, positions.

python3 nav/record_nav.py out.pkl        until Ctrl-C (nav/check.sh starts it when REC_NAV is set)
"""

import math, pickle, sys
import cv2, numpy as np, rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import OccupancyGrid, Path
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from rtabmap_msgs.msg import Info, MapData
from sensor_msgs.msg import Image, PointCloud2
from std_msgs.msg import Float64MultiArray
from tf2_ros import Buffer, TransformListener

rclpy.init()
n = rclpy.create_node("recorder", parameter_overrides=[rclpy.parameter.Parameter("use_sim_time", value=True)])
L = {k: [] for k in ("cam", "words", "loop", "map", "plan", "cost", "cmd", "pose", "truth", "graph", "scan")}
buf = Buffer()
tl = TransformListener(buf, n)
now = lambda: n.get_clock().now().nanoseconds * 1e-9
add = lambda k, *v: L[k].append((now(), *v))
flat = lambda t: (t.translation.x, t.translation.y, 2 * math.atan2(t.rotation.z, t.rotation.w))
tl_ = DurabilityPolicy.TRANSIENT_LOCAL


def grid(k):
    return lambda m: add(
        k,
        (m.info.origin.position.x, m.info.origin.position.y, m.info.resolution),
        np.array(m.data, np.int8).reshape(m.info.height, m.info.width),
    )


def words(m):  # the newest place in memory: which image points RTAB-Map keeps as visual words
    for k in m.nodes:
        if k.word_kpts:
            add(
                "words",
                k.id,
                k.stamp,
                np.array([(p.pt.x, p.pt.y, p.size) for p in k.word_kpts], np.float32),
                np.array(k.word_id_keys, np.int64),
            )
    add(
        "graph",
        np.array([(p.position.x, p.position.y) for p in m.graph.poses], np.float32),
        np.array([(l.from_id, l.to_id, l.type) for l in m.graph.links], np.int32),
        np.array(m.graph.poses_id, np.int32),
    )


def info(m):
    s = dict(zip(m.stats_keys, m.stats_values))
    add(
        "loop",
        m.ref_id,
        m.loop_closure_id,
        m.proximity_detection_id,
        {
            k: v
            for k, v in s.items()
            if "inliers" in k.lower() or "Memory/" in k and "size" in k.lower() or k.startswith("Timing/Total")
        },
    )


def pose():
    try:
        add("pose", *flat(buf.lookup_transform("map", "base_link", Time()).transform))
    except Exception:
        pass


def image(m):
    add(
        "cam",
        m.header.stamp.sec + m.header.stamp.nanosec * 1e-9,
        cv2.imencode(
            ".jpg", np.frombuffer(m.data, np.uint8).reshape(m.height, m.width), [cv2.IMWRITE_JPEG_QUALITY, 90]
        )[1],
    )


def scan(m):  # laser points on the floor plan, robot frame (lidar axes are the body's, lean ignored)
    p = np.frombuffer(m.data, np.float32).reshape(-1, 3)
    add("scan", p[(p[:, 2] > -0.35) & (p[:, 2] < 0.5), :2][::3].astype(np.float16))


for T, topic, f, q in (
    (Image, "/camera/rgb", image, 5),
    (MapData, "/mapData", words, 5),
    (Info, "/info", info, 10),
    (PointCloud2, "/lidar", scan, 5),
    (OccupancyGrid, "/map", grid("map"), QoSProfile(depth=1, durability=tl_)),
    (OccupancyGrid, "/local_costmap/costmap", grid("cost"), QoSProfile(depth=1, durability=tl_)),
    (
        Path,
        "/plan",
        lambda m: add("plan", np.array([(p.pose.position.x, p.pose.position.y) for p in m.poses], np.float32)),
        1,
    ),
    (Twist, "/cmd_vel", lambda m: add("cmd", m.linear.x, m.angular.z), 5),
    (
        Float64MultiArray,
        "/truth",
        lambda m: add("truth", *m.data) if len(L["truth"]) == 0 or now() - L["truth"][-1][0] > 0.1 else None,
        1,
    ),
):
    n.create_subscription(T, topic, f, q)
n.create_timer(0.1, pose)
try:
    rclpy.spin(n)
except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException, rclpy._rclpy_pybind11.RCLError):
    pass  # the last: Ctrl-C while it waits for messages
pickle.dump(L, open(sys.argv[1], "wb"))
print({k: len(v) for k, v in L.items()})
