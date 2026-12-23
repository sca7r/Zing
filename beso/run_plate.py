"""BESO of Zing's yoke plate (8 mm PETG, XZ plane), loads x SF2. Writes pocket outlines for the FreeCAD macro."""

import json, math, numpy as np, matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.path import Path
from scipy.ndimage import gaussian_filter
from skimage import measure

from beso import beso

RH, RX, RZ, LR, BRG = 34, 87, 28, 18, 21.0  # hub r, rod x/z, rod lobe r, bearing seat r
h = 1.0
x0, z0 = -36.0, -48.0
nx, nz = 144, 96


def circ(cx, cz, r, n=90):
    return [(cx + r * math.cos(2 * math.pi * i / n), cz + r * math.sin(2 * math.pi * i / n)) for i in range(n)]


def hull(p):
    p = sorted(set(p))
    cr = lambda o, a, b: (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])
    lo, up = [], []
    for q in p:
        while len(lo) >= 2 and cr(lo[-2], lo[-1], q) <= 0:
            lo.pop()
        lo.append(q)
    for q in reversed(p):
        while len(up) >= 2 and cr(up[-2], up[-1], q) <= 0:
            up.pop()
        up.append(q)
    return lo[:-1] + up[:-1]


poly = hull(circ(0, 0, RH) + circ(RX, RZ, LR) + circ(RX, -RZ, LR))
cx = x0 + h * (np.arange(nx) + 0.5)
cz = z0 + h * (np.arange(nz) + 0.5)
X, Z = np.meshgrid(cx, cz)
pts = np.c_[X.ravel(), Z.ravel()]
inside = Path(poly).contains_points(pts).reshape(nz, nx)
inner = Path(poly).contains_points(pts, radius=-6.0).reshape(nz, nx) | Path(poly).contains_points(
    pts, radius=6.0
).reshape(nz, nx)
# 3 mm printed perimeter: element is "edge" if the shrunk polygon does not contain it
shr = hull(circ(0, 0, RH - 3) + circ(RX, RZ, LR - 3) + circ(RX, -RZ, LR - 3))
edge = inside & ~Path(shr).contains_points(pts).reshape(nz, nx)
r = np.hypot(X, Z)
void = r < BRG
solid = (
    inside
    & ~void
    & (
        edge
        | (r < BRG + 6)
        | (np.hypot(X - RX, Z - RZ) < 10)
        | (np.hypot(X - RX, Z + RZ) < 10)
        | (np.hypot(X - 50, Z) < 5)
        | ((X > 76) & (X < 100) & (np.abs(Z) > 38))
    )
)
design = inside & ~void & ~solid

W, T = 12.3, 4400.0  # N gravity share per plate, Nmm torque per plate (SF2 incl.)
ft = T / (2 * math.hypot(RX, RZ))
cases = []
for th in (0, 90, 180, 270):
    gx, gz = W / 2 * math.cos(math.radians(th)), W / 2 * math.sin(math.radians(th))
    for sgn in (1, -1):
        c = []
        for zr in (RZ, -RZ):
            tx, tz = -zr / math.hypot(RX, zr), RX / math.hypot(RX, zr)
            c.append((RX, zr, gx + sgn * ft * tx, gz + sgn * ft * tz))
        cases.append(c)
fixed = lambda xn, zn: (
    (np.hypot(xn, zn) >= BRG - 0.01) & (np.hypot(xn, zn) <= BRG + 1.01)
)  # bearing seat + integral gear hub

x, vm, hist, its = beso(x0, z0, h, nx, nz, design, solid, fixed, cases, vf=0.30, t=8.0, rmin=3.0)
area_full = (inside & ~void).sum() * h * h
area_opt = (x > 0.5).sum() * h * h
print(f"iterations {its}; area {area_full:.0f} -> {area_opt:.0f} mm2 ({100 * (1 - area_opt / area_full):.0f}% removed)")
print(f"max von Mises {vm.max():.2f} MPa (PETG ~50 MPa yield; loads already x2)")

# pocket outlines: smooth the void field, contour, keep holes fully inside the plate
f = gaussian_filter((x < 0.5).astype(float) * design.astype(float), 1.0)
holes = []
for cnt in measure.find_contours(f, 0.5):
    P_ = [(x0 + h * (c[1] + 0.5), z0 + h * (c[0] + 0.5)) for c in cnt]
    poly_ = measure.approximate_polygon(np.array(P_), tolerance=0.6)
    if len(poly_) < 5:
        continue
    a = 0.5 * abs(np.dot(poly_[:, 0], np.roll(poly_[:, 1], 1)) - np.dot(poly_[:, 1], np.roll(poly_[:, 0], 1)))
    if a < 25:
        continue  # skip slivers < 25 mm2
    holes.append([[round(float(px), 2), round(float(pz), 2)] for px, pz in poly_[:-1]])
json.dump({"yoke_plate": holes}, open("zing_beso.json", "w"))
print(
    f"{len(holes)} pockets, total {sum(0.5 * abs(np.dot(np.array(hh)[:, 0], np.roll(np.array(hh)[:, 1], 1)) - np.dot(np.array(hh)[:, 1], np.roll(np.array(hh)[:, 0], 1))) for hh in holes):.0f} mm2"
)

fig, ax = plt.subplots(1, 2, figsize=(12, 4.2))
ax[0].imshow(
    np.where(inside & ~void, x, np.nan),
    origin="lower",
    extent=[x0, x0 + nx * h, z0, z0 + nz * h],
    cmap="Greys",
    vmin=0,
    vmax=1,
)
for hh in holes:
    hh = np.array(hh + [hh[0]])
    ax[0].plot(hh[:, 0], hh[:, 1], "r-", lw=1)
ax[0].set_title("BESO layout + pockets (red)")
ax[0].set_aspect("equal")
im = ax[1].imshow(
    np.where(x > 0.5, vm, np.nan), origin="lower", extent=[x0, x0 + nx * h, z0, z0 + nz * h], cmap="inferno"
)
plt.colorbar(im, ax=ax[1], label="von Mises, MPa (worst of 8 cases)")
ax[1].set_title("stress in optimised plate")
ax[1].set_aspect("equal")
plt.tight_layout()
plt.savefig("beso_yoke_plate.png", dpi=110)
