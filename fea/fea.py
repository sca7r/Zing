# usage: fea.py PART [size] [order]   linear static, CalculiX. N, mm, MPa. Knock loads from docs/cad-changes.md: 134 N per wheel, side force at full grip
import sys, os, subprocess, numpy as np, gmsh

Q = "/home/claude/work/q/"
W = "/home/claude/work/fea/"
CCX = "/home/claude/tools/mm/envs/fea/bin/ccx"
CP = np.array([0, 197.5, -420.35])
AX = np.array([0, 197.5, -370.0])
LC = 157.5
CASES = {"side_out": ((0, 134, 134), CP), "side_in": ((0, -134, 134), CP), "step": ((134, 0, 134), AX)}
MAT = {
    "SteerHousing": (69e3, 0.33),
    "Knuckle": (69e3, 0.33),
    "SteerShaft": (71e3, 0.33),
    "LegClamp": (2000.0, 0.37),
    "LidarBracket": (69e3, 0.33),
}


def mesh(part, h, order):
    gmsh.initialize()
    gmsh.option.setNumber("General.Terminal", 0)
    gmsh.model.occ.importShapes(Q + part + "_L.step" if os.path.exists(Q + part + "_L.step") else Q + part + ".step")
    gmsh.model.occ.synchronize()
    for k, v in (
        ("Mesh.MeshSizeMax", h),
        ("Mesh.MeshSizeMin", h * 0.3),
        ("Mesh.MeshSizeFromCurvature", 12),
        ("Mesh.ElementOrder", order),
        ("Mesh.Algorithm3D", 10),
        ("Mesh.SecondOrderLinear", 1),
    ):
        gmsh.option.setNumber(k, v)
    gmsh.model.mesh.generate(3)
    t, c, _ = gmsh.model.mesh.getNodes()
    et = {1: 4, 2: 11}[order]
    el, en = gmsh.model.mesh.getElementsByType(et)
    gmsh.finalize()
    X = np.zeros((int(t.max()) + 1, 3))
    X[t.astype(int)] = c.reshape(-1, 3)
    E = en.astype(int).reshape(-1, 10 if order == 2 else 4)
    if order == 2:
        E = E[:, [0, 1, 2, 3, 4, 5, 6, 7, 9, 8]]
    u, inv = np.unique(E, return_inverse=True)
    return X[u], inv.reshape(E.shape) + 1


def surf(E):
    q = E.shape[1] == 10
    T = [([0, 1, 2], [4, 5, 6]), ([0, 1, 3], [4, 8, 7]), ([1, 2, 3], [5, 9, 8]), ([0, 2, 3], [6, 9, 7])]
    F = np.concatenate([E[:, a + (m if q else [])] for a, m in T])
    _, i, n = np.unique(np.sort(F[:, :3], 1), axis=0, return_index=True, return_counts=True)
    return np.unique(F[i[n == 1]]) - 1


def rbe3(X, ids, F, p):  # statically equivalent nodal forces
    r = X[ids]
    c = r.mean(0)
    d = r - c
    M = np.cross(np.array(p) - c, F)
    I = np.sum(d * d) * np.eye(3) - d.T @ d
    a = np.linalg.solve(I, M)
    return np.array(F) / len(ids) + np.cross(a, d)


def bearing(X, ids, R):  # radial push on the loaded half of a bore, vertical axis
    d = X[ids][:, :2] - [0, LC]
    n = d / np.linalg.norm(d, axis=1)[:, None]
    m = np.hypot(*R[:2])
    w = np.clip(n @ (np.array(R[:2]) / m), 0, None)
    f = np.c_[n * w[:, None], 0 * w]
    return f * (m / np.linalg.norm(f.sum(0)))


def setup(part, X, E):
    s = surf(E)
    P = X[s]
    r = np.hypot(P[:, 0], P[:, 1] - LC)
    near = lambda m: s[m]
    loads = {}
    if part == "Knuckle":
        fix = near((abs(r - 10) < 0.05) & (P[:, 2] > -300.1))
        rb = np.hypot(P[:, 0], P[:, 2] + 370)
        ld = near((P[:, 1] > 160.9) & (P[:, 1] < 169.1) & (rb < 9.7))
        for k, (F, p) in CASES.items():
            loads[k] = [(ld, rbe3(X, ld, F, p))]
    if part == "LegClamp":
        rh = np.hypot(P[:, 0], P[:, 2])
        fix = near(abs(rh - 15.15) < 0.05)
        ld = near((np.maximum(abs(P[:, 0]), abs(P[:, 1] - LC)) < 12.85) & (P[:, 2] < -34.9) & (P[:, 2] > -79.9))
        for k, (F, p) in CASES.items():
            loads[k] = [(ld, rbe3(X, ld, F, p))]
    if part == "SteerHousing":
        z1, z2 = -274.0, -249.0
        q = np.maximum(abs(P[:, 0]), abs(P[:, 1] - LC))
        fix = near((q < 12.7) & (P[:, 2] > -242.9))
        B = [near((abs(r - 16) < 0.05) & (abs(P[:, 2] - z) < 3.6)) for z in (z1, z2)]
        top = near((r < 16) & (r > 13.9) & (abs(P[:, 2] + 245.5) < 0.05))
        for k, (F, p) in CASES.items():
            F = np.array(F, float)
            d = np.array(p) - [0, LC, 0]
            zF = d[2]  # lateral: R1+R2=F ; moment incl. Fz offset
            R = []
            for ax in (0, 1):
                Mt = F[ax] * zF - F[2] * d[ax]
                R2 = (Mt - F[ax] * z1) / (z2 - z1)
                R.append((F[ax] - R2, R2))
            R1, R2 = np.array([R[0][0], R[1][0]]), np.array([R[0][1], R[1][1]])
            print("  bearing loads", k, np.round(np.hypot(*R1)), np.round(np.hypot(*R2)))
            loads[k] = [
                (B[0], bearing(X, B[0], R1)),
                (B[1], bearing(X, B[1], R2)),
                (top, np.tile([0, 0, F[2] / len(top)], (len(top), 1))),
            ]
    return fix, loads


def write(fn, part, X, E, fix, loads, extra=""):
    Em, nu = MAT[part]
    ty = "C3D10" if E.shape[1] == 10 else "C3D4"
    with open(fn, "w") as f:
        f.write("*NODE,NSET=NALL\n" + "".join(f"{i},{a:.5f},{b:.5f},{c:.5f}\n" for i, (a, b, c) in enumerate(X, 1)))
        f.write(
            f"*ELEMENT,TYPE={ty},ELSET=EALL\n"
            + "".join(f"{i}," + ",".join(map(str, e)) + "\n" for i, e in enumerate(E, 1))
        )
        f.write("*NSET,NSET=NFIX\n" + "".join(f"{i + 1},\n" for i in fix) + extra)
        f.write(f"*MATERIAL,NAME=M\n*ELASTIC\n{Em},{nu}\n*SOLID SECTION,ELSET=EALL,MATERIAL=M\n*BOUNDARY\nNFIX,1,3\n")
        for k, L in loads.items():
            f.write("*STEP\n*STATIC\n*CLOAD,OP=NEW\n")
            tot = {}
            for ids, fo in L:
                for i, v in zip(ids, fo):
                    tot[i] = tot.get(i, 0) + v
            f.write(
                "".join(f"{i + 1},{a + 1},{v[a]:.6g}\n" for i, v in tot.items() for a in range(3) if abs(v[a]) > 1e-12)
            )
            f.write("*NODE FILE\nU\n*EL FILE\nS\n*EL PRINT,ELSET=EALL\nS\n*END STEP\n")


def frd(fn, n):
    U, S = [], []
    cur = None
    for l in open(fn):
        if l.startswith(" -4"):
            nm = l.split()[1]
            cur = np.zeros((n, 6)) if nm in ("STRESS", "DISP") else None
            (S if nm == "STRESS" else U if nm == "DISP" else []).append(cur)
        elif l.startswith(" -1") and cur is not None:
            v = [float(l[13 + 12 * k : 25 + 12 * k]) for k in range((len(l.rstrip()) - 13) // 12)]
            cur[int(l[3:13]) - 1, : len(v)] = v
        elif l.startswith(" -3"):
            cur = None
    return U, S


vm = lambda s: np.sqrt(
    0.5 * ((s[:, 0] - s[:, 1]) ** 2 + (s[:, 1] - s[:, 2]) ** 2 + (s[:, 2] - s[:, 0]) ** 2)
    + 3 * (s[:, 3] ** 2 + s[:, 4] ** 2 + s[:, 5] ** 2)
)


def run(part, h=2.5, order=2):
    X, E = mesh(part, h, order)
    fix, loads = setup(part, X, E)
    print(
        part,
        len(X),
        "nodes",
        len(E),
        "elements, fixed",
        len(fix),
        "loaded",
        [len(i) for i, _ in next(iter(loads.values()))],
    )
    write(W + part + ".inp", part, X, E, fix, loads)
    subprocess.run([CCX, part], cwd=W, stdout=subprocess.DEVNULL, env={**os.environ, "OMP_NUM_THREADS": "2"})
    U, S = frd(W + part + ".frd", len(X))
    lid = np.unique(np.concatenate([i for L in loads.values() for i, _ in L] + [fix]))
    free = np.ones(len(X), bool)
    from scipy.spatial import cKDTree

    d, _ = cKDTree(X[lid]).query(X)
    free = d > 1.5
    for k, u, s in zip(loads, U, S):
        v = vm(s)
        i = np.argmax(np.where(free, v, 0))
        print(
            f"  {k}: peak {v[i]:.1f} MPa at {np.round(X[i], 1)}, 99.9% {np.percentile(v[free], 99.9):.1f}, max move {np.linalg.norm(u[:, :3], axis=1).max():.3f} mm"
        )


if __name__ == "__main__":
    run(sys.argv[1], float(sys.argv[2]) if len(sys.argv) > 2 else 2.5)
