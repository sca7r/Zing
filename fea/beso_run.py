import sys, os, shutil, subprocess, numpy as np

import fea

part, ratio, h = sys.argv[1], sys.argv[2], float(sys.argv[3])
X, E = fea.mesh(part, h, 1)
fix, loads = fea.setup(part, X, E)
C = X[E - 1].mean(1)
if part == "Knuckle":
    r = np.hypot(C[:, 0], C[:, 1] - 157.5)
    rb = np.hypot(C[:, 0], C[:, 2] + 370)
    fr = (C[:, 2] > -300) | (rb < 13)
else:
    r = np.hypot(C[:, 0], C[:, 1] - 157.5)
    fr = (
        (r < 18)
        | (C[:, 0] > 17.5)
        | ((abs(C[:, 1] - 157.5) < 6) & (abs(C[:, 0]) > 16.5) & (C[:, 2] < -266))
        | (np.min([np.hypot(C[:, 1] - 157.5, C[:, 2] - z) for z in (-232, -212)], 0) < 4)
    )
print(part, len(E), "elements, frozen", fr.sum())
d = f"/home/claude/work/fea/b_{part}"
shutil.rmtree(d, ignore_errors=True)
os.makedirs(d)
Em, nu = fea.MAT[part]


def es(n, m):
    i = np.where(m)[0] + 1
    return f"*ELSET,ELSET={n}\n" + "".join(",".join(map(str, i[k : k + 10])) + ",\n" for k in range(0, len(i), 10))


fea.write(d + "/m.inp", part, X, E, fix, loads, es("opt", ~fr) + es("fro", fr))
s = (
    open(d + "/m.inp")
    .read()
    .replace(
        "*SOLID SECTION,ELSET=EALL,MATERIAL=M",
        "*SOLID SECTION,ELSET=opt,MATERIAL=M\n*SOLID SECTION,ELSET=fro,MATERIAL=M",
    )
)
open(d + "/m.inp", "w").write(s)
src = "/home/claude/tools/beso_src/"
for f in os.listdir(src):
    if f.endswith(".py"):
        shutil.copy(src + f, d)
c = open(d + "/beso_conf.py").read()
i = c.index("elset_name =")
j = c.index("mass_goal_ratio")
k = lambda n, o: (
    f'''
elset_name="{n}"
domain_optimized[elset_name]={o}
domain_density[elset_name]=[2.7e-15,2.7e-9]
domain_thickness[elset_name]=[1.0,1.0]
domain_offset[elset_name]=0.0
domain_orientation[elset_name]=[]
domain_FI[elset_name]=[[("stress_von_Mises",1e9)],[("stress_von_Mises",110.0)]]
domain_material[elset_name]=["*ELASTIC\\n{Em * 1e-6},{nu}","*ELASTIC\\n{Em},{nu}"]
domain_same_state[elset_name]=False
'''
)
c = c[:i] + k("opt", True) + k("fro", False) + c[j:]
import re

c = re.sub(r"\npath_calculix = .*", f'\npath_calculix = "{fea.CCX}"', c, count=1)
c = c.replace('file_name = "Plane_Mesh.inp"', 'file_name = "m.inp"')
c = re.sub(r"\nmass_goal_ratio = \S+", f"\nmass_goal_ratio = {ratio}", c)
c = re.sub(r"\nfilter_list = .*", f'\nfilter_list = [["simple", {2 * h}]]', c)
c = re.sub(r"\nmass_removal_ratio = \S+", "\nmass_removal_ratio = 0.05", c)
c = re.sub(r"\nsave_iteration_results = \S+", "\nsave_iteration_results = 0", c)
c = c.replace('save_resulting_format = "inp vtk"', 'save_resulting_format = "csv"')
open(d + "/beso_conf.py", "w").write(c)
np.savez(d + "/mesh.npz", X=X, E=E, C=C, fr=fr)
p = subprocess.run(
    [sys.executable, "beso_main.py"],
    cwd=d,
    capture_output=True,
    text=True,
    env={**os.environ, "OMP_NUM_THREADS": "2", "MPLBACKEND": "Agg"},
)
print(p.stdout[-700:], p.stderr[-900:])
print(os.listdir(d))
