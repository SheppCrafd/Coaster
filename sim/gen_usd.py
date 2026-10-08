"""
gen_usd.py -- writes sim/lekiwi_bot.usda (an OpenUSD model) from hardware/params.py.

    pip install usd-core
    python sim/gen_usd.py

Why: this is a model for Isaac Sim / Omniverse, for LATER. For example, you could run the
simulation comparison with random variations on a computer that HAS an NVIDIA RTX graphics card
(a school or library lab, or a rented cloud computer). The file holds the parts and how they
connect, the collision shapes, the weights and the joints. The RTX LiDAR and the ultrasonic
sensor are added inside Isaac Sim itself, because they need RTX. They go at
/lekiwi_bot/lidar_link and /lekiwi_bot/ultrasonic_link, and this file already defines where those are.

Units: metres, with Z pointing up (the Isaac Sim convention).
"""

from __future__ import annotations

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "hardware"))
import params as P                      # noqa: E402

OUT = Path(__file__).parent / "lekiwi_bot.usda"
M = 1e-3


def m(x): return x * M


def main() -> None:
    try:
        from pxr import Usd, UsdGeom, UsdPhysics, Gf, Sdf, UsdShade  # noqa: F401
    except ImportError:
        sys.exit("pip install usd-core   (the `pxr` package) and re-run")

    stage = Usd.Stage.CreateNew(str(OUT))
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    stage.SetDefaultPrim(stage.DefinePrim("/lekiwi_bot", "Xform"))

    root = "/lekiwi_bot"
    art = stage.GetPrimAtPath(root)
    UsdPhysics.ArticulationRootAPI.Apply(art)

    def rigid(path, mass, size, xyz, color, shape="Cube"):
        prim = stage.DefinePrim(path, shape)
        g = UsdGeom.Cube(prim) if shape == "Cube" else UsdGeom.Cylinder(prim)
        xf = UsdGeom.Xformable(prim)
        xf.AddTranslateOp().Set(Gf.Vec3d(*xyz))
        if shape == "Cube":
            g.GetSizeAttr().Set(1.0)
            xf.AddScaleOp().Set(Gf.Vec3f(*size))
        else:
            g.GetRadiusAttr().Set(size[0])
            g.GetHeightAttr().Set(size[1])
            g.GetAxisAttr().Set("Y")
        UsdGeom.Gprim(prim).GetDisplayColorAttr().Set([Gf.Vec3f(*color)])
        UsdPhysics.CollisionAPI.Apply(prim)
        UsdPhysics.RigidBodyAPI.Apply(prim)
        mapi = UsdPhysics.MassAPI.Apply(prim)
        mapi.GetMassAttr().Set(mass)
        return prim

    def frame(path, xyz):
        prim = stage.DefinePrim(path, "Xform")
        UsdGeom.Xformable(prim).AddTranslateOp().Set(Gf.Vec3d(*xyz))
        return prim

    # The base. The origin is the middle of the driven (rear) axle. The body reaches forward to the caster
    body_cx = m(P.CASTER_X / 2 - 20)
    body_l, body_w, body_h = m(P.CASTER_X + 90), m(P.TRACK_WIDTH - 34), m(0.028 * 1000)
    rigid(f"{root}/base_link", 1.15, (body_l, body_w, body_h),
          (body_cx, 0, m(P.CHASSIS_TOP_Z - 14)), (0.20, 0.22, 0.25))

    # 2 driven rear wheels on the axle (x=0), each with a turning joint
    wr, wl = m(P.WHEEL_DIAMETER / 2), m(P.WHEEL_WIDTH)
    wheels = {
        "wheel_l": (0.0, +P.TRACK_WIDTH / 2),
        "wheel_r": (0.0, -P.TRACK_WIDTH / 2),
    }
    for name, (x, y) in wheels.items():
        rigid(f"{root}/{name}", 0.05, (wr, wl), (m(x), m(y), wr),
              (0.12, 0.12, 0.12), shape="Cylinder")
        j = UsdPhysics.RevoluteJoint.Define(stage, f"{root}/{name}_joint")
        j.CreateBody0Rel().SetTargets([f"{root}/base_link"])
        j.CreateBody1Rel().SetTargets([f"{root}/{name}"])
        j.CreateAxisAttr().Set("Y")
        j.CreateLocalPos0Attr().Set(Gf.Vec3f(m(x), m(y), wr - m(P.CHASSIS_TOP_Z - 14)))
        j.CreateLocalPos1Attr().Set(Gf.Vec3f(0, 0, 0))

    # The free front caster: a small body with low friction, fixed to the base
    cr = m(P.CASTER_BALL_D / 2)
    rigid(f"{root}/caster", 0.01, (2 * cr, 2 * cr, 2 * cr), (m(P.CASTER_X), 0, cr),
          (0.35, 0.35, 0.38), shape="Cube")
    jc = UsdPhysics.FixedJoint.Define(stage, f"{root}/caster_joint")
    jc.CreateBody0Rel().SetTargets([f"{root}/base_link"])
    jc.CreateBody1Rel().SetTargets([f"{root}/caster"])

    # The sensor positions (the RTX sensors attach here in Isaac Sim)
    frame(f"{root}/lidar_link", (m(P.FRONT_MOUNT_CENTER_X), 0, m(P.SENSOR_PLANE_Z)))
    # Ultrasonic: a head that keeps spinning, with the HC-SR04 on an arm
    frame(f"{root}/ultrasonic_rotor_link", (m(P.SPIN_AXIS_X), 0, m(P.SENSOR_PLANE_Z)))
    frame(f"{root}/ultrasonic_rotor_link/ultrasonic_link",
          (m(P.SONAR_ARM_RADIUS), 0, 0))
    pj = UsdPhysics.RevoluteJoint.Define(stage, f"{root}/ultrasonic_spin_joint")
    pj.CreateBody0Rel().SetTargets([f"{root}/base_link"])
    pj.CreateBody1Rel().SetTargets([f"{root}/ultrasonic_rotor_link"])
    pj.CreateAxisAttr().Set("Z")            # no limits: it spins without end
    pj.CreateLocalPos0Attr().Set(Gf.Vec3f(m(P.SPIN_AXIS_X), 0,
                                          m(P.SENSOR_PLANE_Z - (P.CHASSIS_TOP_Z - 14))))

    stage.GetRootLayer().Save()
    print(f"wrote {OUT}")
    # Open it again to check it
    chk = Usd.Stage.Open(str(OUT))
    prims = [p.GetPath().pathString for p in chk.Traverse()]
    print(f"  USD opens clean -- {len(prims)} prims")
    for pth in prims:
        print(f"    {pth}")


if __name__ == "__main__":
    main()
