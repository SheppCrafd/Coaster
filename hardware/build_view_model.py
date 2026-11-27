"""Builds the small robot model that the RANGE 3D view draws: src/robot/range3d/robot.glb.

    .venv-rl/Scripts/python.exe hardware/build_view_model.py

It takes the printed parts from hardware/robot_assembled.glb, the bought parts from
hardware/build/kit (made by build_stl.py), and the tub expander with the roof raised on it.
Every node is named "<group>/<part>". The view shows "chassis" and "kit" always, and only the
group of the sensor that is running ("lidar" or "ultrasonic"). "us_spin" is the part of the
ultrasonic head that turns; the view turns it to the head's real angle.
Lengths are in metres, Z up, origin at the middle of the driven axle on the floor.
"""
from pathlib import Path

import numpy as np
import trimesh

HW = Path(__file__).resolve().parent
OUT = HW.parent / "src" / "robot" / "range3d" / "robot.glb"
MAX_FACES = 12000   # only the very detailed parts are thinned; hard thinning tore holes in the model
RAISE_M = 0.040        # the tub expander lifts the roof by this much

KIT = {   # part: (group, colour)
    "wheel_left": ("wheel_l", (30, 30, 32)), "wheel_right": ("wheel_r", (30, 30, 32)),   # their own groups: the view turns them
    "motor_left": ("kit", (230, 190, 40)), "motor_right": ("kit", (230, 190, 40)),
    "plate": ("kit", (170, 210, 230)), "caster": ("kit", (90, 90, 95)),
    "pi": ("kit", (40, 140, 70)), "l298n": ("kit", (200, 40, 40)), "bank": ("kit", (50, 50, 60)),
    "battery_holder": ("kit", (40, 40, 40)), "gy521": ("kit", (40, 90, 170)),
    "ld19": ("lidar", (25, 25, 28)),
    "servo": ("ultrasonic", (40, 40, 140)), "as5600": ("ultrasonic", (120, 40, 140)),
    "slip_ring": ("ultrasonic", (160, 160, 165)), "hcsr04": ("us_spin", (30, 90, 200)),
}
SPIN = {"us_head", "us_rotor"}      # printed parts that turn with the HC-SR04


def small(m: trimesh.Trimesh) -> trimesh.Trimesh:
    m = m.copy()
    m.merge_vertices()                      # shared corners: a smaller file and smooth, unbroken surfaces
    if len(m.faces) > MAX_FACES:
        m = m.simplify_quadric_decimation(face_count=MAX_FACES)
    m.remove_unreferenced_vertices()
    return m


def paint(m, rgb):
    """One plain, non-metal colour per part (a colour per triangle split every corner apart)."""
    m.visual = trimesh.visual.TextureVisuals(material=trimesh.visual.material.PBRMaterial(
        baseColorFactor=[*rgb, 255], metallicFactor=0.0, roughnessFactor=0.75))
    return m


def main() -> None:
    scene = trimesh.Scene()
    src = trimesh.load(HW / "robot_assembled.glb")
    for node in src.graph.nodes_geometry:
        T, g = src.graph[node]
        group, part = node.split("/")
        m = src.geometry[g].copy()
        m.apply_transform(T)
        rgb = tuple(int(c) for c in m.visual.main_color[:3])
        if part == "roof":
            m.apply_translation([0, 0, RAISE_M])
        if part in SPIN:
            group = "us_spin"
        scene.add_geometry(paint(small(m), rgb), node_name=f"{group}/{part}", geom_name=part)
    exp = trimesh.load(HW / "stl" / "tub_expander.stl")
    exp.apply_translation([-exp.bounds[0][0] - 73.5, -(exp.bounds[0][1] + exp.bounds[1][1]) / 2, 93.0])
    exp.apply_scale(0.001)
    scene.add_geometry(paint(small(exp), (205, 205, 200)), node_name="chassis/tub_expander", geom_name="tub_expander")
    for part, (group, rgb) in KIT.items():
        m = trimesh.load(HW / "build" / "kit" / f"{part}.stl")
        m.apply_scale(0.001)
        scene.add_geometry(paint(small(m), rgb), node_name=f"{group}/{part}", geom_name=part)
    OUT.parent.mkdir(parents=True, exist_ok=True)
    OUT.write_bytes(scene.export(file_type="glb"))
    print(f"wrote {OUT} ({OUT.stat().st_size / 1e6:.2f} MB, {len(scene.geometry)} parts)")


if __name__ == "__main__":
    main()
