"""
assemble.py -- stack every printed STL + a proxy box for each bought part into
ONE file you can open in Blender (or any viewer): hardware/robot_assembled.glb

    pip install trimesh scipy
    python hardware/generate.py        # writes hardware/stl/*.stl first
    python hardware/assemble.py        # -> hardware/robot_assembled.glb
    # Blender:  File > Import > glTF 2.0 (.glb)   -- parts come in as named objects

Robot frame (same as params.py):  +X forward, +Y left, +Z up,
origin = rotation centre on the floor.  Units in the GLB are METRES.

Printed parts are the real meshes; bought parts (Pi, L298N, wheels, LD19,
sonar head, battery, IMU board) are grey proxy boxes so the whole thing reads
at a glance.  Two configs are laid out side by side: LiDAR (left) and the
spinning sonar turret (right, shifted +260 mm in Y so they don't overlap).
"""
from __future__ import annotations

import sys
from pathlib import Path

import numpy as np
import trimesh

HW = Path(__file__).parent
sys.path.insert(0, str(HW))
import params as P                                    # noqa: E402

STL = HW / "stl"
MM = 1e-3
_GREY = [150, 150, 155, 255]
_PRINT = [70, 130, 200, 255]
_SPIN = [200, 120, 70, 255]


def _load(name, color):
    m = trimesh.load_mesh(STL / f"{name}.stl")
    m.visual.face_colors = color
    return m


def _box(x, y, z, at, color=_GREY, name=""):
    b = trimesh.creation.box(extents=(x, y, z))
    b.apply_translation(at)
    b.visual.face_colors = color
    return b


def _wheel(at):
    c = trimesh.creation.cylinder(radius=P.WHEEL_DIAMETER / 2, height=P.WHEEL_WIDTH, sections=48)
    c.apply_transform(trimesh.transformations.rotation_matrix(np.pi / 2, (1, 0, 0)))  # axis -> Y
    c.apply_translation(at)
    c.visual.face_colors = [40, 40, 40, 255]
    return c


def build(y_shift=0.0, config="lidar") -> list[trimesh.Trimesh]:
    z_deck0 = P.DECK_Z0
    z_deck_top = P.DECK_TOP_Z
    fm = P.FRONT_MOUNT_CENTER_X
    S = np.array([0.0, y_shift, 0.0])
    parts: list[trimesh.Trimesh] = []

    def add(m, tr):
        m = m.copy()
        m.apply_translation(np.array(tr, float) + S)
        parts.append(m)

    # ---- chassis + drivetrain (shared): 2 driven wheels on the rear axle
    #      (origin), 1 free caster forward ----
    add(_box(P.CASTER_X + 90, P.DECK_WID_Y + 10, P.CHASSIS_PLATE_THICKNESS,
             (P.CASTER_X / 2 - 20, 0, P.CHASSIS_TOP_Z - P.CHASSIS_PLATE_THICKNESS / 2),
             _GREY, "chassis"), (0, 0, 0))
    for sy in (-1, 1):
        add(_wheel((0.0, sy * P.TRACK_WIDTH / 2, P.WHEEL_DIAMETER / 2)), (0, 0, 0))
    _cast = trimesh.creation.icosphere(radius=P.CASTER_BALL_D / 2)   # caster ball proxy
    _cast.visual.face_colors = [90, 90, 95, 255]
    add(_cast, (P.CASTER_X, 0, P.CASTER_BALL_D / 2))

    # ---- printed: deck, imu_bracket ----
    add(_load("deck", _PRINT), (0, 0, z_deck0))
    add(_load("imu_bracket", _PRINT), (P.IMU_XY[0], P.IMU_XY[1], z_deck_top))
    add(_box(P.IMU_PCB_L, P.IMU_PCB_W, P.IMU_PCB_T,
             (P.IMU_XY[0], P.IMU_XY[1], z_deck_top + P.IMU_BRACKET_H + P.IMU_PCB_T / 2),
             [60, 160, 90, 255], "MPU-6050"), (0, 0, 0))

    # ---- bought proxies (shared) ----
    add(_box(*( [P.PI_BOARD_W, P.PI_BOARD_L] if abs(P.PI_YAW - 90) < 1e-6
               else [P.PI_BOARD_L, P.PI_BOARD_W] ) + [P.PI_COMPONENT_H + 1.5],
             (P.PI_XY[0], P.PI_XY[1], z_deck_top + P.PI_STANDOFF_H + (P.PI_COMPONENT_H + 1.5) / 2)),
        (0, 0, 0))
    add(_box(P.L298N_PCB_L, P.L298N_PCB_W, P.L298N_HEIGHT,
             (P.L298N_XY[0], P.L298N_XY[1], P.CHASSIS_TOP_Z - P.L298N_HEIGHT / 2 - 2)), (0, 0, 0))
    add(_box(P.BATT_L, P.BATT_W, P.BATT_H,
             (P.BATT_XY[0], P.BATT_XY[1], P.CHASSIS_TOP_Z - P.CHASSIS_PLATE_THICKNESS - P.BATT_H / 2)),
        (0, 0, 0))

    # ---- front sensor stack, per config ----
    if config == "lidar":
        add(_load("lidar_mast", _PRINT), (fm, 0, z_deck_top))
        add(_box(P.LIDAR_BODY_L, P.LIDAR_BODY_W, P.LIDAR_BODY_H,
                 (fm, 0, P.LIDAR_BASE_Z + P.LIDAR_BODY_H / 2), [30, 30, 35, 255]), (0, 0, 0))
    else:
        add(_load("sonar_turret_base", _PRINT), (fm, 0, z_deck_top))
        add(_load("sonar_turret_rotor", _SPIN), (fm, 0, P.ROTOR_MESH_BASE_Z))
        add(_load("sonar_rotor_cap", _SPIN), (fm, 0, P.ROTOR_MESH_BASE_Z))
        add(_load("sonar_encoder_post", _PRINT), (fm, 0, z_deck_top))
        add(_box(P.HCSR04_PCB_L, P.HCSR04_PCB_W + P.HCSR04_CAN_D, P.HCSR04_CAN_D + 6,
                 (fm + P.SONAR_ARM_RADIUS, 0, P.SENSOR_PLANE_Z), _SPIN), (0, 0, 0))
    return parts


def main() -> None:
    if not (STL / "deck.stl").exists():
        sys.exit("run  python hardware/generate.py  first")
    scene = trimesh.Scene()
    for i, m in enumerate(build(0.0, "lidar")):
        scene.add_geometry(m, node_name=f"lidar_cfg/{i:02d}")
    for i, m in enumerate(build(260.0, "sonar")):
        scene.add_geometry(m, node_name=f"sonar_cfg/{i:02d}")
    scene.apply_scale(MM)                     # mm -> m
    out = HW / "robot_assembled.glb"
    scene.export(out)
    print(f"wrote {out}   ({len(scene.geometry)} objects)")
    print("Blender:  File > Import > glTF 2.0 (.glb)")


if __name__ == "__main__":
    main()
