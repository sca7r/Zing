"""Zing meets and locks to Ming inside the navigation simulator (sim_node.py): the two programs have to fit together. About 40 s.   python3 nav/check_dock.py"""

import math, os, sys

os.environ.update(ROS_DOMAIN_ID="43", ROS_AUTOMATIC_DISCOVERY_RANGE="LOCALHOST")
os.environ.setdefault("MUJOCO_GL", "egl")
os.environ.pop("WORLD", None)  # its own channel: must not reach a running simulation
import rclpy
import sim_node as N  # first: it knows where MuJoCo is
import mujoco

x, y, a = N.MING
N.SPAWN["map"] = (x + 1.15 * math.cos(a), y + 1.15 * math.sin(a), a + math.pi)  # face to face, 1.15 m apart
rclpy.init()
s = N.Sim(rclpy.create_node("check_dock"), "stowed", "map", True)
s.m.opt.timestep = 0.002
Z, G = s.units
Z.peer.want = True
i = 0
while s.d.time < 60 and not Z.peer.state == G.peer.state == N.P.MINGLE:
    if i % 5 == 0:
        s.control()
    mujoco.mj_step(s.m, s.d)
    i += 1
print(f"{s.d.time:.1f} s: Zing {N.P.NAMES[Z.peer.state]}, Ming {N.P.NAMES[G.peer.state]}")
sys.exit(Z.peer.state != N.P.MINGLE or G.peer.state != N.P.MINGLE)
