"""Point of no return: the lean from which Zing can still save itself, by formula and in the simulator.   python3 sim/check_lean.py"""

import math, os, sys

os.environ.setdefault("OMP_NUM_THREADS", "1")
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path += [HERE, os.path.join(HERE, "..", ".venv", "lib", f"python3.{sys.version_info[1]}", "site-packages")]
from concurrent.futures import ProcessPoolExecutor
import mujoco
from control import LEG, R, Balance, lean_limit
import robot


def survives(m, b, d, lean, v):
    mujoco.mj_resetData(m, d)
    q = -math.pi / 2
    th = b.rest(q) + lean
    d.qpos[:7] = [0, 0, R + LEG * math.cos(th), math.cos(th / 2), 0, math.sin(th / 2), 0]
    d.qpos[b.jq] = q
    d.qvel[0] = v
    d.qvel[b.jw] = v / R
    mujoco.mj_forward(m, d)
    b.reset()
    b.v = v
    for i in range(2000):
        if i % 5 == 0:
            b.step(v, 0, arm=q, level=False)
        mujoco.mj_step(m, d)
        if d.xmat[b.b][8] < 0.2:
            return False
    return True


def worst(job):
    v, grip = job
    s = robot.load(os.path.join(HERE, "zing.xml"))
    s.delete(s.body("box"))
    for g in s.geoms:
        if g.name == "floor" or g.parent.name.startswith("wheel"):
            g.friction = [grip, 0.005, 0.0001]
    m = s.compile()
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    b = Balance(m, d)
    lo, hi = 0.0, math.radians(80)
    for _ in range(7):
        mid = (lo + hi) / 2
        lo, hi = (mid, hi) if survives(m, b, d, mid, v) else (lo, mid)
    return math.degrees(lo), math.degrees(lean_limit(v, m.body_subtreemass[b.b], grip))


if __name__ == "__main__":
    jobs = [(v, g) for g in (1.0, 0.4) for v in (0, 0.3, 0.5, 0.8, 1.0)]
    with ProcessPoolExecutor(5) as ex:
        out = list(ex.map(worst, jobs))
    print("floor grip  speed   can hold at most (formula)   saved in the simulator")
    for (v, g), (sim, calc) in zip(jobs, out):
        print(f"{g:7.1f}   {v:4.1f} m/s   {calc:12.0f} deg   {sim:18.0f} deg")
