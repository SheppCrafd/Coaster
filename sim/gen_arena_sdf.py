"""
gen_arena_sdf.py  --  writes the Gazebo Harmonic world for the standard cone course.

It reads the same build_hero_course() that the 2-D simulation uses (sim/course_generator.py)
and writes sim/ros2_ws/src/lekiwi_sim/worlds/arena.sdf. The world has a 12 by 20 ft floor,
14 identical cones at the generated positions, a green target circle at the fixed far end,
and a low boundary (for show only).

    python sim/gen_arena_sdf.py

Run it again whenever the course changes. The coordinates match src/robot/course.py: the
origin is the corner at the start end on the low-Y side, and +X runs along the length.
"""

from __future__ import annotations

import os
import sys
from pathlib import Path

sys.path.insert(0, os.path.dirname(__file__))
from render_course_map import build_hero_course        # noqa: E402

OUT = Path(__file__).resolve().parent / "ros2_ws" / "src" / "lekiwi_sim" / "worlds" / "arena.sdf"

CONE_R = 0.0508  # radius, for a cone 4 in across (made smaller than the original 10 in build on 2026-09-11)
CONE_H = 0.2286  # 9 in tall (it was 18 in)


def _cone(i: int, x: float, y: float) -> str:
    return f"""    <model name="cone_{i:02d}">
      <static>true</static><pose>{x:.3f} {y:.3f} {CONE_H/2:.3f} 0 0 0</pose>
      <link name="l">
        <collision name="c"><geometry><cylinder><radius>{CONE_R}</radius><length>{CONE_H}</length></cylinder></geometry></collision>
        <visual name="v"><geometry><cylinder><radius>{CONE_R}</radius><length>{CONE_H}</length></cylinder></geometry>
          <material><ambient>0.90 0.35 0.10 1</ambient><diffuse>0.95 0.40 0.12 1</diffuse></material></visual>
      </link>
    </model>"""


def build() -> str:
    L, _ = build_hero_course()
    length, width = L.length_m, L.width_m
    cx, cy = length / 2.0, width / 2.0                 # the Gazebo world is centred on the middle of the course
    gx, gy = L.goal_x - cx, L.goal_y - cy
    cones = "\n".join(_cone(i + 1, c.x - cx, c.y - cy) for i, c in enumerate(L.cones))
    return f"""<?xml version="1.0"?>
<!-- A Gazebo Harmonic world of the standard cone course. Made by sim/gen_arena_sdf.py. Do not edit it by hand.
     It is {length:.3f} m (along +x) by {width:.3f} m. The origin here is the CENTRE of the course;
     src/robot/course.py puts the origin at a corner (add {cx:.3f}, {cy:.3f} to convert).
     14 identical cones, and a fixed target circle at the far +x end. -->
<sdf version="1.10">
  <world name="arena">

    <physics name="1ms" type="ignored">
      <max_step_size>0.001</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>

    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-contact-system" name="gz::sim::systems::Contact"/>

    <light type="directional" name="sun">
      <direction>-0.4 0.3 -0.9</direction>
      <diffuse>1 1 1 1</diffuse>
      <specular>0.3 0.3 0.3 1</specular>
      <cast_shadows>true</cast_shadows>
    </light>
    <scene><ambient>0.5 0.5 0.5 1</ambient><background>0.8 0.85 0.9 1</background></scene>

    <model name="ground">
      <static>true</static>
      <link name="link">
        <collision name="c">
          <geometry><plane><normal>0 0 1</normal><size>{length + 2:.1f} {width + 2:.1f}</size></plane></geometry>
          <surface><friction><ode><mu>1.0</mu><mu2>1.0</mu2></ode></friction></surface>
        </collision>
        <visual name="v">
          <geometry><plane><normal>0 0 1</normal><size>{length + 2:.1f} {width + 2:.1f}</size></plane></geometry>
          <material><ambient>0.55 0.55 0.55 1</ambient><diffuse>0.6 0.6 0.6 1</diffuse></material>
        </visual>
      </link>
    </model>

    <!-- {length:.2f} x {width:.2f} m course boundary (low, and for show only) -->
    <model name="arena_walls">
      <static>true</static>
      <link name="link">
        <pose>0 0 0.06 0 0 0</pose>
        <visual name="n"><pose>0 {cy:.3f} 0 0 0 0</pose><geometry><box><size>{length + 0.04:.3f} 0.04 0.12</size></box></geometry></visual>
        <visual name="s"><pose>0 {-cy:.3f} 0 0 0 0</pose><geometry><box><size>{length + 0.04:.3f} 0.04 0.12</size></box></geometry></visual>
        <visual name="e"><pose>{cx:.3f} 0 0 0 0 0</pose><geometry><box><size>0.04 {width + 0.04:.3f} 0.12</size></box></geometry></visual>
        <visual name="w"><pose>{-cx:.3f} 0 0 0 0 0</pose><geometry><box><size>0.04 {width + 0.04:.3f} 0.12</size></box></geometry></visual>
      </link>
    </model>

    <!-- the fixed target circle: at the far +x end, in the middle of the width, {L.goal_radius_m * 2:.2f} m across -->
    <model name="goal_zone">
      <static>true</static><pose>{gx:.3f} {gy:.3f} 0.002 0 0 0</pose>
      <link name="l"><visual name="v">
        <geometry><cylinder><radius>{L.goal_radius_m:.4f}</radius><length>0.002</length></cylinder></geometry>
        <material><ambient>0.18 0.66 0.31 0.5</ambient><diffuse>0.18 0.66 0.31 0.5</diffuse></material>
      </visual></link>
    </model>

{cones}

  </world>
</sdf>
"""


def main() -> None:
    OUT.write_text(build(), encoding="utf-8")
    import xml.dom.minidom as _m
    _m.parseString(OUT.read_text(encoding="utf-8"))
    print(f"wrote {OUT}")
    print("  XML OK")


if __name__ == "__main__":
    main()
