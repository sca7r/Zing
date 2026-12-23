"""The small test warehouse of nav/sim_node.py: shelves with printed cartons, end walls."""

import mujoco, numpy as np


def furnish(s, seed=0):
    """Add the warehouse (shelves, cartons, end walls) to any spec."""
    rng = np.random.default_rng(seed)
    w = s.worldbody
    mats = []
    for k in range(8):  # printed cartons: random blocks and bars, different on every material
        a = np.full((64, 64, 3), rng.integers(90, 200, 3), np.uint8)
        for _ in range(14):
            x, y, dx, dy = rng.integers(0, 56, 2).tolist() + rng.integers(3, 22, 2).tolist()
            a[y : y + dy, x : x + dx] = rng.integers(0, 255, 3)
        t = s.add_texture(name=f"t{k}", type=mujoco.mjtTexture.mjTEXTURE_2D, width=64, height=64, nchannel=3)
        t.data = a.tobytes()
        mt = s.add_material(name=f"m{k}")
        mt.textures[mujoco.mjtTextureRole.mjTEXROLE_RGB] = f"t{k}"
        mats.append(f"m{k}")

    def box(p, h, mat=None, c=(0.5, 0.5, 0.55, 1)):
        g = w.add_geom(type=mujoco.mjtGeom.mjGEOM_BOX, pos=p, size=h, contype=0, conaffinity=0)
        if mat:
            g.material = mat
        else:
            g.rgba = c

    def shelf(x0, x1, y, depth):
        for z in (0.05, 0.75, 1.45):
            box([(x0 + x1) / 2, y, z], [(x1 - x0) / 2, depth / 2, 0.02])
        x = x0 + 0.2
        while x < x1 - 0.2:
            for z in (0.07, 0.77, 1.47):
                if rng.random() < 0.85:
                    h = rng.uniform([0.12, 0.12, 0.1], [0.2, depth / 2 - 0.02, 0.28])
                    box([x, y + rng.uniform(-0.04, 0.04), z + h[2]], h, rng.choice(mats))
            x += rng.uniform(0.4, 0.6)

    shelf(1.2, 4.8, 2.0, 1.2)
    shelf(-1.5, 7.5, -1.4, 0.6)
    shelf(-1.5, 7.5, 5.4, 0.6)
    for x in (-1.9, 7.9):
        box([x, 2, 1.2], [0.05, 4, 1.2], c=(0.8, 0.8, 0.78, 1))
        [
            box([x - np.sign(x - 3) * 0.1, y, z], [0.04, 0.25, 0.2], rng.choice(mats))
            for y in np.arange(-0.8, 5.2, 1.0)
            for z in (0.5, 1.2)
        ]
