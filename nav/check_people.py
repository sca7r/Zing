"""Do the simulated people get on with their walks? Two who met head-on used to turn round, meet again and pace up and down for good.

python3 nav/check_people.py [seed ...]        about 3 s each
"""

import os, sys

os.environ["PEOPLE"] = "4"
import numpy as np
import sim_node as N
import warehouse

T, DT, STUCK = 600, 0.05, 90  # s simulated, s per step, s within 1.5 m of one point that count as stuck

if __name__ == "__main__":
    worst = 0
    for seed in map(int, sys.argv[1:] or range(1, 7)):
        s = N.mujoco.MjSpec()
        N.People.known = warehouse.furnish(s, 0)
        N.People.add(s.worldbody)
        m = s.compile()
        people = N.People(m, N.mujoco.MjData(m), seed)
        way = []
        for _ in range(int(T / DT)):
            people.walk(DT, [])
            way.append([p["at"] for p in people.P])
        way = np.array(way)[:: int(1 / DT)]  # one a second
        gap = min(np.hypot(*(way[:, a] - way[:, b]).T).min() for a in range(4) for b in range(a))
        longest = 0
        for k in range(4):
            i = 0
            for j in range(len(way)):
                while np.hypot(*(way[i : j + 1, k] - way[i : j + 1, k].mean(0)).T).max() > 1.5:
                    i += 1
                longest = max(longest, j - i + 1)
        print(f"seed {seed}: longest in one place {longest} s, nearest to each other {gap:.2f} m", flush=True)
        worst = max(worst, longest)
    assert worst < STUCK, f"somebody paced up and down for {worst} s"
    print("people: all get on with their walks")
