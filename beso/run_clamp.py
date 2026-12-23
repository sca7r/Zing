"""BESO of Zing's leg clamp (PETG, XZ profile, 32.6 mm thick in Y), loads x SF2. Adds 'leg_clamp' pockets to zing_beso.json."""

import json, numpy as np, matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from scipy.ndimage import gaussian_filter
from skimage import measure
from beso import beso

RB, RC, SW, SS, Z0, ZT, T = (
    15.15,
    27.0,
    17.0,
    12.8,
    -80.0,
    -35.0,
    32.6,
)  # bore, clamp ring, socket outer/inner half-width, socket bottom/top, thickness
h = 0.5
x0, z0 = -28.0, -81.0
nx, nz = 112, 218
cx = x0 + h * (np.arange(nx) + 0.5)
cz = z0 + h * (np.arange(nz) + 0.5)
X, Z = np.meshgrid(cx, cz)
r = np.hypot(X, Z)
inside = (r < RC) | ((np.abs(X) <= SW) & (Z >= Z0) & (Z <= 0))
leg = (np.abs(X) < SS) & (Z < ZT)  # aluminium leg in the socket, bolted through the walls (modelled as fixed-in solid)
void = r < RB
shrunk = (r < RC - 3) | ((np.abs(X) <= SW - 3) & (Z >= Z0 + 3) & (Z <= 0))
solid = (
    inside
    & ~void
    & (
        ~shrunk
        | (r < RB + 3)
        | ((np.abs(X) < SS + 3) & (Z < ZT + 3))  # 3 mm walls round every face
        | ((np.abs(X) < 8) & (Z > -37) & (Z < -14))  # cable passage leg -> tube
        | ((np.abs(Z) < 4) & (r > RB))
        | ((np.abs(X) < 6) & (Z > 0))
        | leg
    )
)  # cross-bolt band, tube top cable hole, leg
design = inside & ~void & ~solid


def line(xa, za, xb, zb, fx, fz, n=9):  # spread a force along a line of nodes
    return [(xa + (xb - xa) * k / (n - 1), za + (zb - za) * k / (n - 1), fx / n, fz / n) for k in range(n)]


Fv = 90.0  # N up: half the robot x2 bump x SF2
M = 60 * 313 + 4000  # Nmm: 30 N push at the wheel x SF2 (313 mm lever) + 2 Nm wheel-torque reaction x SF2
F = M / 41.0
cases = []
for s in (1, -1):  # leg bending fore/aft: shear + couple at the leg's lower end (z=-80)
    c = (
        line(-SS + 1, Z0 + 1, SS - 1, Z0 + 1, s * 60, 0)
        + line(SS - 3, Z0 + 1, SS - 1, Z0 + 1, 0, s * M / (2 * (SS - 2)))
        + line(-SS + 1, Z0 + 1, -SS + 3, Z0 + 1, 0, -s * M / (2 * (SS - 2)))
    )
    cases.append(c)
    cases.append(c + line(-SS + 1, Z0 + 1, SS - 1, Z0 + 1, 0, Fv))
fixed = lambda xn, zn: (np.hypot(xn, zn) >= RB - 0.01) & (np.hypot(xn, zn) <= RB + 1.01)

x, vm, hist, its = beso(x0, z0, h, nx, nz, design, solid, fixed, cases, vf=0.35, t=T, rmin=2.0)
a0 = (inside & ~void & ~leg).sum() * h * h
a1 = ((x > 0.5) & ~leg).sum() * h * h
print(
    f"iterations {its}; area {a0:.0f} -> {a1:.0f} mm2 ({100 * (1 - a1 / a0):.0f}% removed); max von Mises {vm.max():.1f} MPa (PETG ~50 yield, loads x2)"
)
f = gaussian_filter((x < 0.5).astype(float) * design.astype(float), 1.5)
holes = []
for cnt in measure.find_contours(f, 0.5):
    P_ = np.array([(x0 + h * (c[1] + 0.5), z0 + h * (c[0] + 0.5)) for c in cnt])
    p = measure.approximate_polygon(P_, tolerance=0.4)
    if len(p) < 5:
        continue
    A = 0.5 * abs(np.dot(p[:, 0], np.roll(p[:, 1], 1)) - np.dot(p[:, 1], np.roll(p[:, 0], 1)))
    if A < 20:
        continue
    holes.append([[round(float(a), 2), round(float(b), 2)] for a, b in p[:-1]])
J = json.load(open("zing_beso.json"))
J["leg_clamp"] = holes
json.dump(J, open("zing_beso.json", "w"))
tot = sum(
    0.5
    * abs(
        np.dot(np.array(q)[:, 0], np.roll(np.array(q)[:, 1], 1))
        - np.dot(np.array(q)[:, 1], np.roll(np.array(q)[:, 0], 1))
    )
    for q in holes
)
print(f"{len(holes)} pockets, {tot:.0f} mm2 -> {tot * T / 1000 * 1.27:.0f} g saved per clamp")
fig, ax = plt.subplots(1, 2, figsize=(9, 6))
ext = [x0, x0 + nx * h, z0, z0 + nz * h]
ax[0].imshow(np.where(inside & ~void, x, np.nan), origin="lower", extent=ext, cmap="Greys", vmin=0, vmax=1)
for q in holes:
    q = np.array(q + [q[0]])
    ax[0].plot(q[:, 0], q[:, 1], "r-", lw=1)
ax[0].set_title("BESO leg clamp + pockets (red)")
ax[0].set_aspect("equal")
im = ax[1].imshow(np.where(x > 0.5, vm, np.nan), origin="lower", extent=ext, cmap="inferno")
plt.colorbar(im, ax=ax[1], label="von Mises MPa")
ax[1].set_title("stress, worst of 4 cases")
ax[1].set_aspect("equal")
plt.tight_layout()
plt.savefig("beso_leg_clamp.png", dpi=110)
v = vm[(x > 0.5) & ~leg]
print("vm percentiles 50/90/99/99.9:", np.round(np.percentile(v, [50, 90, 99, 99.9]), 1))
iy, ix = np.unravel_index(np.argmax(vm), vm.shape)
print(f"peak at x={cx[ix]:.1f} z={cz[iy]:.1f}")
