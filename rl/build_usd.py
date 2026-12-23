"""sim/zing.xml + sim/robot.py -> rl/zing.usda for Isaac Lab (Newton). MuJoCo stays the source of truth; rerun after a sim export.

    .venv/bin/python rl/build_usd.py

Training model: the arms are fused into the yoke (grip open on a 140 mm box) and the box is left out, because the env
adds the payload as yoke mass. The steering joints are fused straight ahead (one robot alone never steers).
That leaves 3 joints: wheel_L, wheel_R, swing. Ming differs by 45 g in the arm tips,
which the env's mass randomisation covers.
"""

import os, sys
import mujoco, numpy as np
from pxr import Gf, Usd, UsdGeom, UsdPhysics

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.append(os.path.join(HERE, "..", "sim"))
from robot import load

GEO = mujoco.mjtGeom


def training_model(xml=os.path.join(HERE, "..", "sim", "zing.xml")):
    s = load(xml)
    s.delete(s.body("box"))
    for x in list(s.excludes) + list(s.equalities) + list(s.sensors):
        s.delete(x)  # they pin the arm bodies
    s.delete(s.actuator("squeeze"))
    for n in ("steer_L", "steer_R"):
        s.delete(s.actuator(n))
    for n in ("slide_L", "slide_R", "steer_L", "steer_R"):
        s.delete(s.joint(n))
    s.compiler.fusestatic = True
    return s.compile()


def quat(q):
    return Gf.Quatf(float(q[0]), *map(float, q[1:]))


def build(m, out):
    d = mujoco.MjData(m)
    d.qpos[:] = 0
    d.qpos[3] = 1
    mujoco.mj_kinematics(m, d)  # base at the origin, joints at 0
    st = Usd.Stage.CreateNew(out)
    UsdGeom.SetStageUpAxis(st, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(st, 1.0)
    UsdPhysics.SetStageKilogramsPerUnit(st, 1.0)
    root = UsdGeom.Xform.Define(st, "/Robot").GetPrim()
    st.SetDefaultPrim(root)
    UsdPhysics.ArticulationRootAPI.Apply(root)
    for b in range(1, m.nbody):
        p = f"/Robot/{m.body(b).name}"
        x = UsdGeom.Xform.Define(st, p)
        x.AddTranslateOp().Set(Gf.Vec3d(*map(float, d.xpos[b])))
        x.AddOrientOp().Set(quat(d.xquat[b]))
        UsdPhysics.RigidBodyAPI.Apply(x.GetPrim())
        ma = UsdPhysics.MassAPI.Apply(x.GetPrim())
        ma.CreateMassAttr(float(m.body_mass[b]))
        ma.CreateCenterOfMassAttr(Gf.Vec3f(*map(float, m.body_ipos[b])))
        ma.CreateDiagonalInertiaAttr(Gf.Vec3f(*map(float, m.body_inertia[b])))
        ma.CreatePrincipalAxesAttr(quat(m.body_iquat[b]))
    for g in range(m.ngeom):
        b = m.geom_bodyid[g]
        if b == 0 or not m.geom_contype[g] or m.geom(g).name.startswith("pad"):
            continue
        p, sz = f"/Robot/{m.body(b).name}/col_{g}", m.geom_size[g]
        t = m.geom_type[g]
        if t == GEO.mjGEOM_BOX:
            c = UsdGeom.Cube.Define(st, p)
            c.CreateSizeAttr(2.0)
            scale = sz
        elif t == GEO.mjGEOM_SPHERE:
            c = UsdGeom.Sphere.Define(st, p)
            c.CreateRadiusAttr(float(sz[0]))
            scale = None
        else:
            c = (UsdGeom.Capsule if t == GEO.mjGEOM_CAPSULE else UsdGeom.Cylinder).Define(st, p)
            scale = None
            c.CreateRadiusAttr(float(sz[0]))
            c.CreateHeightAttr(float(2 * sz[1]))
            c.CreateAxisAttr("Z")
        x = UsdGeom.Xformable(c)
        x.AddTranslateOp().Set(Gf.Vec3d(*map(float, m.geom_pos[g])))
        x.AddOrientOp().Set(quat(m.geom_quat[g]))
        if scale is not None:
            x.AddScaleOp().Set(Gf.Vec3f(*map(float, scale)))
        UsdPhysics.CollisionAPI.Apply(c.GetPrim())
    for j in range(m.njnt):
        if m.jnt_type[j] != mujoco.mjtJoint.mjJNT_HINGE:
            continue
        b, pa = m.jnt_bodyid[j], m.body_parentid[m.jnt_bodyid[j]]
        ax = m.jnt_axis[j]
        assert abs(abs(ax[1]) - 1) < 1e-9, "expects Y hinges"
        flip = Gf.Quatf(1, 0, 0, 0) if ax[1] > 0 else Gf.Quatf(0, 1, 0, 0)  # -Y axis: turn both frames about X
        rj = UsdPhysics.RevoluteJoint.Define(st, f"/Robot/joints/{m.joint(j).name}")
        rj.CreateAxisAttr("Y")
        rj.CreateBody0Rel().SetTargets([f"/Robot/{m.body(pa).name}"])
        rj.CreateBody1Rel().SetTargets([f"/Robot/{m.body(b).name}"])
        rj.CreateLocalPos0Attr(Gf.Vec3f(*map(float, m.body_pos[b])))
        rj.CreateLocalPos1Attr(Gf.Vec3f(0))
        rj.CreateLocalRot0Attr(flip)
        rj.CreateLocalRot1Attr(flip)
        if m.jnt_limited[j]:
            rj.CreateLowerLimitAttr(float(np.degrees(m.jnt_range[j, 0])))
            rj.CreateUpperLimitAttr(float(np.degrees(m.jnt_range[j, 1])))
        dr = UsdPhysics.DriveAPI.Apply(rj.GetPrim(), "angular")
        dr.CreateStiffnessAttr(0.0)
        dr.CreateDampingAttr(0.0)
    st.GetRootLayer().Save()


if __name__ == "__main__":
    m = training_model()
    out = os.path.join(HERE, "zing.usda")
    if os.path.exists(out):
        os.remove(out)
    build(m, out)
    full = load(os.path.join(HERE, "..", "sim", "zing.xml")).compile()
    want = full.body_subtreemass[full.body("base").id]
    st = Usd.Stage.Open(out)
    got = sum(UsdPhysics.MassAPI(p).GetMassAttr().Get() for p in st.Traverse() if p.HasAPI(UsdPhysics.MassAPI))
    print(
        "bodies",
        [m.body(i).name for i in range(1, m.nbody)],
        "| joints",
        [m.joint(i).name for i in range(1, m.njnt)],
        f"| mass {got:.3f} kg (sim {want:.3f})",
    )
    assert abs(got - want) < 1e-3
