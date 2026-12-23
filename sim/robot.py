"""The robot for every simulation: zing.xml / ming.xml from the CAD, plus names the programs look for (lidar body, tag plates, status lights), and the
numbers of its sensors and motors. A model from before 23 Dec 2026 (without steering joints) does not work with this file.
"""

import os
import mujoco, numpy as np

TYRE, OFFSET = (
    0.0503,
    0.04,
)  # m: wheel radius (CAD, tyre of the wheel motor); wheel centre outboard of the steering axis
# sensor places: found by a search (every combination, every carrying pose and Mingle), then the front height by finding ramp edges and measuring boxes with it
FOV, NOISE = (
    (65, 90),
    0.16,
)  # Orbbec Gemini 335 (RGB-D): depth, deg wide and tall when upright; stereo error in pixels = 1.5 % at 2 m, the most its data sheet allows
RGB, RGB_F = (
    (55, 86),
    960 / np.tan(np.radians(43)),
)  # its colour picture, 1080 x 1920 upright: field of view, focal length in pixels
CAM, CAM_YAW = np.array([0.0450, 0.1610, -0.130]), 13  # front pair, upright inside the leg covers, each 13 deg outward
CAMS = {
    "cam_front": (CAM, CAM_YAW, 0, FOV[1]),
    "cam_front_R": (CAM * [1, -1, 1], -CAM_YAW, 0, FOV[1]),
    "cam_rear": (np.array([-0.056, 0, -0.010]), 180, 20, FOV[0]),
}  # lens, deg outward, deg down, picture height in deg (the legs' cameras stand upright). Rear: in the back of the horizontal beam, lying
LIDAR = np.array(
    [-0.0765, 0.1750, -0.240]
)  # 3D (Mid-360 class), against the back of the left leg: sees what the wheels would hit

ARM_STALL, ARM_FREE, ARM_MAX = (
    19.6,
    3.93,
    11.8,
)  # Nm locked and rad/s free at the arms: two STS3250 (4.9 Nm, seller's data) through 2:1; never more than the gear teeth take (12 Nm, docs/cad-changes.md)


def arm_motor(m, d, act, dof):
    """Sets what the arm servos can give at the speed they have now."""
    w = d.qvel[dof] / ARM_FREE
    m.actuator_forcerange[act] = -np.clip(ARM_STALL * (1 + w), 0, ARM_MAX), np.clip(ARM_STALL * (1 - w), 0, ARM_MAX)


def cam_axes(name):
    """Columns: MuJoCo camera x, y, z in the body frame."""
    a, t = np.radians(CAMS[name][1:3])
    f = np.array([np.cos(a) * np.cos(t), np.sin(a) * np.cos(t), -np.sin(t)])
    x = np.array([np.sin(a), -np.cos(a), 0])
    return np.c_[x, np.cross(-f, x), -f]


def load(xml):
    s = mujoco.MjSpec.from_file(xml)
    s.meshdir = os.path.join(os.path.dirname(os.path.abspath(xml)), s.meshdir)
    base = s.body("base")
    fixed = dict(contype=0, conaffinity=0, group=1, mass=0)
    B, C = mujoco.mjtGeom.mjGEOM_BOX, mujoco.mjtGeom.mjGEOM_CYLINDER
    base.add_body(name="lidar", pos=LIDAR)  # where the rays start; its mass and shape are part of the leg
    for k, g in (("tag_plate", -1), ("tag_plate_L", 1)):
        base.add_geom(
            name=k, type=B, size=[0.0003, 0.0182, 0.036], pos=[0.0493, g * 0.158, -0.045], rgba=[1, 1, 1, 1], **fixed
        )  # docking tags, on both legs
    for n, g in (("L", 1), ("R", -1)):
        base.add_geom(
            name=f"led_{n}",
            type=C,
            size=[0.016, 0.0015, 0],
            pos=[0, g * 0.1795, 0],
            quat=[0.5**0.5, 0.5**0.5, 0, 0],
            rgba=[0.1, 0.9, 0.2, 1],
            **fixed,
        )  # status light: green = free or safe to touch, red = moving or keep off
    return s


if __name__ == "__main__":
    here = os.path.dirname(os.path.abspath(__file__))
    for path in ("zing.xml", "../../ming/sim/ming.xml"):
        m = load(os.path.join(here, path)).compile()
        d = mujoco.MjData(m)
        mujoco.mj_forward(m, d)
        b = m.body("base").id
        X = d.xmat[b].reshape(3, 3)
        for n, (p, *_, fovy) in CAMS.items():  # the numbers here and the CAD's must be the same cameras
            c = m.camera(n).id
            assert (
                np.allclose(X.T @ (d.cam_xpos[c] - d.xpos[b]), p, atol=2e-4)
                and np.allclose(X.T @ d.cam_xmat[c].reshape(3, 3), cam_axes(n), atol=1e-3)
                and m.cam_fovy[c] == fovy
            ), n
        assert np.allclose(X.T @ (d.site("lidar").xpos - d.xpos[b]), LIDAR, atol=2e-4)
        w = d.body("wheel_L").xpos - d.body("steer_L").xpos
        assert abs(w[1] - OFFSET) < 1e-6
        assert any(
            m.geom_bodyid[g] == m.body("wheel_L").id
            and m.geom_type[g] == mujoco.mjtGeom.mjGEOM_CYLINDER
            and abs(m.geom_size[g][0] - TYRE) < 1e-6
            for g in range(m.ngeom)
        ), "wheel radius"
        print(
            f"{os.path.basename(path)}: {m.body_subtreemass[b]:.2f} kg, {m.nu} motors, cameras, lidar and wheels where the programs expect them"
        )
