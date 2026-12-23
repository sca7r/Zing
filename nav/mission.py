"""The whole job from one command: Zing finds itself, drives to Ming, they lock, drive as Mingle, and part. Start with

nav/check.sh mission 0 db:=<map> ming:=true
"""

import math, sys, time
from std_msgs.msg import Bool, String
from check_nav import Check

MEET = 1.15  # hip distance where docking takes over: arms can swing up without touching
JOINED_GOALS = [(3.0, 3.85, math.pi), (0.2, 3.85, math.pi)]

c = Check()
say = c.nav.create_publisher(Bool, "/mingle", 1)
st = [""]
c.nav.create_subscription(String, "/mingle_state", lambda m: st.__setitem__(0, m.data), 1)
t0 = time.time()


def log(s):
    print(f"{time.time() - t0:4.0f} s  {s}", flush=True)


def until(pair, limit):  # both robots in this state
    c.wait(lambda: st[0].split()[:2] == [pair, pair] or c.truth[4], limit, f"both robots {pair} (now {st[0]})")
    if c.truth[4]:
        sys.exit("fell")


c.wait(lambda: c.truth and c.map and c.where() and st[0], 90, "the stack")
c.nav._waitForNodeToActivate("bt_navigator")
c.find_self()
c.note()
log(f"Zing knows where it is ({c.err[-1][0] * 100:.0f} cm off)")
hits = c.truth[3]
c.err.clear()
c.wait(lambda: len(st[0].split()) == 5, 10, "Ming's position by radio")
x, y, yaw = map(float, st[0].split()[2:])
r, _ = c.go(x + MEET * math.cos(yaw), y + MEET * math.sin(yaw), yaw + math.pi)
log(f"Zing in front of Ming: {r}")
if r != "ok":
    sys.exit(1)
say.publish(Bool(data=True))
until("MINGLE", 90)
log("locked: Mingle")
time.sleep(4)
done = 0
for g in JOINED_GOALS:
    r, t = c.go(*g, limit=120)
    done += r == "ok"
    log(
        f"Mingle to ({g[0]}, {g[1]}): {r}, {t:.0f} s, stopped {100 * math.hypot(c.truth[0] - g[0], c.truth[1] - g[1]):.0f} cm away"
    )
say.publish(Bool(data=False))
until("SOLO", 40)
log(f"parted; collisions {c.truth[3] - hits:.0f}, worst position error {100 * max(e[0] for e in c.err):.0f} cm")
sys.exit(done < len(JOINED_GOALS) or c.truth[3] > hits)
