"""
Draws a generated cone course as a floor plan, seen from above and marked with its sizes. It also
prints the measurements in feet and inches, and in metres, for marking the course out on a real floor.

It needs only matplotlib and the course generator (numpy), so it runs on any normal computer. It is
useful for previewing courses, and for making the build drawing for the real standard course.

How to use it:
    python render_course_map.py --seed 0 --out hero_course.png
    python render_course_map.py --hero --out hero_course.png   # the fixed, buildable layout; see build_hero_course()
"""

from __future__ import annotations

import argparse
import math
import os
import sys
from dataclasses import replace

sys.path.insert(0, os.path.dirname(__file__))   # course_generator.py sits next to this file
sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "src", "robot"))

# matplotlib is imported only inside render_course_png(). build_hero_course() uses only the
# course generator, and the simulation imports it without needing matplotlib installed.
from course_generator import (
    CourseGeneratorCfg,
    CourseLayout,
    ConeSpec,
    generate_course,
    validate_layout,
)
import course as robot_course

M_TO_IN = 39.3701

_SHAPE_COLOR = {"cone": "#e2622a", "pylon": "#d9a441", "barrel": "#2f6f9f"}

# A different colour for each cone, only to make the map easy to read. The real cones are all one
# colour (the standard course is deliberately made only of "cone"-shaped cones; see
# build_hero_course()). This has nothing to do with the random variation in the simulation.
_CONE_PALETTE = [
    "#e2622a", "#2f6f9f", "#3fa34d", "#a04fc9", "#d9a441", "#c9455b", "#3fb6b6", "#7a7a7a",
]



def _seed(text: str) -> int:
    n = int(text)
    if n < 0:
        raise argparse.ArgumentTypeError("must be 0 or more")
    return n

def feet_inches(meters: float) -> str:
    total_in = meters * M_TO_IN
    feet = int(total_in // 12)
    inches = total_in - feet * 12
    return f'{feet}\'{inches:.1f}"'


def build_hero_course(seed: int = 0) -> tuple[CourseLayout, CourseGeneratorCfg]:
    """
    A fixed course that can really be built: 20 ft long by 12 ft wide (6.096 m by 3.6576 m, well above the
    minimum of 100 sq ft or 9.29 sq m), with 14 identical cones and a target circle 3 ft across.
    (This is bigger than the simulation's usual 0.7 m or 27 in target. It is easier to mark, and
    to see when you walk the course.) Using one shape and size keeps the build simple. The start
    is not fixed to one point; see the start handling below, and the note in print_build_spec().

    The target is fixed at the far end, in the middle of the width. This matches the generator's own
    usual placement (goal_x = length - margin/2, goal_y = width/2). So "the target always stays the
    same" happens naturally. Only the cones, and where you start the robot, change if you want a
    different run. The target and the course outline do not move.

    After the course is generated, the cone and target positions are rounded to the nearest inch
    (easier with a tape measure) and checked again. If rounding ever breaks a safety check, the next
    course number is tried, instead of quietly handing out an invalid course. The example start
    marker is rounded too, but it is only an example. course_generator.py now draws the start from the
    whole open area. So for the physical build, any point in the shaded safe area on the map works, not
    just the one marked.
    """
    fixed_cone_radius = 0.055  # 55 mm radius = a 110 mm base (under the 127 mm or 5 in limit)
    fixed_cone_height = 0.22   # 220 mm tall (under the 240 mm limit). It prints in one piece on a bed under 250 mm
    cfg = CourseGeneratorCfg(
        width_range_m=(3.6576, 3.6576),  # 12 ft, fixed (the lowest and highest are equal, so the outline is the same every time)
        length_range_m=(6.096, 6.096),  # 20 ft, fixed
        num_cones_range=(14, 14),  # raised from 8, because the 12 by 20 ft area had a lot of empty space with 8
        goal_radius_m=0.4572,  # 3 ft diameter
    )
    # Use only real traffic-cone shapes, all one fixed size, for the physical build. Do NOT use
    # the simulation's wide size range (0.25 to 2 ft tall, 0.125 to 1 ft across; see CONE_SIZE_RANGE_M
    # in course_generator.py). The standard course is one fixed real build, and all its cones stay
    # identical and are not affected by the wider range used in the simulation.
    import course_generator as _cg

    original_shapes = _cg.CONE_SHAPES
    original_range = _cg.CONE_SIZE_RANGE_M
    _cg.CONE_SHAPES = ("cone",)
    _cg.CONE_SIZE_RANGE_M = {"radius": (fixed_cone_radius, fixed_cone_radius), "height": (fixed_cone_height, fixed_cone_height)}
    try:
        s = seed
        while True:
            layout = generate_course(s, cfg)
            rounded = _round_layout_to_inch(layout)
            hx, hy, hdeg = robot_course.STANDARD_COURSE.spawn
            rounded = replace(
                rounded,
                spawn_x=hx,
                spawn_y=hy,
                spawn_heading_rad=math.radians(hdeg),
            )
            ok, reason = validate_layout(rounded, cfg)
            if ok:
                return rounded, cfg
            s += 1  # rounding broke a safety check, so try the next course number instead of using this one
    finally:
        _cg.CONE_SHAPES = original_shapes
        _cg.CONE_SIZE_RANGE_M = original_range


def build_mini_course() -> CourseLayout:
    """The fixed seven-cone course shared by the robot, evaluator, and build drawing."""
    spec = robot_course.MINI_COURSE
    return CourseLayout(
        seed=0, width_m=spec.width_m, length_m=spec.length_m,
        cones=[ConeSpec(x, y, spec.cone_radius_m, spec.cone_height_m, "cone")
               for x, y in spec.cones_xy],
        goal_x=spec.goal_xy[0], goal_y=spec.goal_xy[1], goal_radius_m=spec.goal_radius_m,
        spawn_x=spec.spawn[0], spawn_y=spec.spawn[1],
        spawn_heading_rad=math.radians(spec.spawn[2]),
    )


def _round_layout_to_inch(layout: CourseLayout) -> CourseLayout:
    inch = 1.0 / M_TO_IN
    r = lambda v: round(v / inch) * inch
    rounded_cones = [
        type(c)(x=r(c.x), y=r(c.y), radius=r(c.radius), height=r(c.height), shape=c.shape)
        for c in layout.cones
    ]
    return CourseLayout(
        seed=layout.seed,
        width_m=r(layout.width_m),
        length_m=r(layout.length_m),
        cones=rounded_cones,
        goal_x=r(layout.goal_x),
        goal_y=r(layout.goal_y),
        goal_radius_m=r(layout.goal_radius_m),
        spawn_x=r(layout.spawn_x),
        spawn_y=r(layout.spawn_y),
        spawn_heading_rad=layout.spawn_heading_rad,
    )


def print_build_spec(layout: CourseLayout, fixed_start: bool = False) -> None:
    print(f"=== Cone course build spec (seed {layout.seed}) ===")
    print(
        f"Course footprint: {feet_inches(layout.length_m)} long (nav axis) x "
        f"{feet_inches(layout.width_m)} wide  ({layout.length_m:.2f}m x {layout.width_m:.2f}m)"
    )
    print("The origin (0,0) is the corner at the START end, on the low-Y side. Measure X along the")
    print("length of the course, and Y across its width, from that corner.\n")

    if fixed_start:
        print(f"START -- fixed: X={feet_inches(layout.spawn_x)} ({layout.spawn_x:.2f}m)  "
              f"Y={feet_inches(layout.spawn_y)} ({layout.spawn_y:.2f}m), facing +X.")
    else:
        print(
        f"START -- NOT fixed. Put the robot down anywhere in the shaded safe area on the map "
        f"(anywhere at least 0.7 ft / 0.2 m from a cone or the target). "
        f"The example point used for this printout is X={feet_inches(layout.spawn_x)} "
        f"({layout.spawn_x:.2f}m)  Y={feet_inches(layout.spawn_y)} ({layout.spawn_y:.2f}m). "
        f"The robot can face any direction, not just down the length of the course. "
        f"The simulation also uses a fully random direction."
        )
    print(
        f"TARGET (fixed: always the same spot, and never moved between runs):  "
        f"center X={feet_inches(layout.goal_x)} ({layout.goal_x:.2f}m)   "
        f"Y={feet_inches(layout.goal_y)} ({layout.goal_y:.2f}m)   "
        f"diameter={feet_inches(layout.goal_radius_m * 2)} ({layout.goal_radius_m * 2:.2f}m)"
    )
    print()
    cone_dia_in = layout.cones[0].radius * 2 * M_TO_IN if layout.cones else 0.0
    cone_h_in = layout.cones[0].height * M_TO_IN if layout.cones else 0.0
    print(
        f"Cones ({len(layout.cones)} cones, each "
        f"{cone_dia_in:.0f} in across the base and {cone_h_in:.0f} in tall, all identical):"
    )
    for i, c in enumerate(layout.cones, start=1):
        print(f"  #{i}: X={feet_inches(c.x):<8} ({c.x:.2f}m)   Y={feet_inches(c.y):<8} ({c.y:.2f}m)")


def render_course_png(layout: CourseLayout, out_path: str, title: str, clearance_m: float = 0.2,
                      fixed_start: bool = False, spawn_label: str = "EXAMPLE SPAWN") -> None:
    import matplotlib.patches as mpatches
    import matplotlib.pyplot as plt
    from matplotlib.ticker import FuncFormatter

    fig, ax = plt.subplots(figsize=(12, 9 * layout.width_m / layout.length_m + 1.5))

    # The whole floor is washed pale green, meaning "safe to start the robot anywhere in here". (The
    # start is no longer one fixed point; see course_generator.py.) The clearance discs around the cones
    # and the target are drawn on top in the "not safe" colour, and cut holes out of that green.
    ax.add_patch(
        mpatches.Rectangle((0, 0), layout.length_m, layout.width_m, facecolor="#eaf7ec", edgecolor="none", zorder=0)
    )
    for c in layout.cones:
        ax.add_patch(
            mpatches.Circle((c.x, c.y), c.radius + clearance_m, facecolor="#fbeaea", edgecolor="none", zorder=1)
        )
    ax.add_patch(
        mpatches.Circle(
            (layout.goal_x, layout.goal_y), layout.goal_radius_m + clearance_m,
            facecolor="#fbeaea", edgecolor="none", zorder=1,
        )
    )

    ax.add_patch(
        mpatches.Rectangle((0, 0), layout.length_m, layout.width_m, fill=False, edgecolor="black", linewidth=2, zorder=5)
    )

    # The target. It is drawn on top, in a different colour and with hatching, so it reads as "fixed" compared with the cones
    ax.add_patch(
        mpatches.Circle(
            (layout.goal_x, layout.goal_y),
            layout.goal_radius_m,
            facecolor="#2fa84f",
            alpha=0.35,
            edgecolor="#1c6b31",
            linewidth=2,
            hatch="//",
            zorder=2,
        )
    )
    ax.annotate(
        f"GOAL\n3 ft DIAMETER\nX={feet_inches(layout.goal_x)}\nY={feet_inches(layout.goal_y)}",
        (layout.goal_x, layout.goal_y),
        ha="center",
        va="center",
        fontsize=8,
        fontweight="bold",
        color="#1c6b31",
        zorder=6,
    )

    for i, c in enumerate(layout.cones, start=1):
        color = _CONE_PALETTE[(i - 1) % len(_CONE_PALETTE)]
        ax.add_patch(mpatches.Circle((c.x, c.y), c.radius, facecolor=color, edgecolor="black", zorder=3))
        ax.annotate(f"#{i}", (c.x, c.y), ha="center", va="center", fontsize=8, color="white", fontweight="bold", zorder=4)
        ax.annotate(
            f"X={feet_inches(c.x)}\nY={feet_inches(c.y)}",
            (c.x, c.y - c.radius - 0.12),
            ha="center",
            va="top",
            fontsize=7,
        )

    # The standard course start is NOT fixed. The mini course intentionally has one marked start.
    # (anywhere at least `clearance_m` from a cone or the target, which means anywhere you
    # could stand the robot without it touching something). This marker is only one example. It is
    # drawn faded and dashed on purpose, so it does not look like "the" start point.
    ax.plot(layout.spawn_x, layout.spawn_y, marker="s", markersize=9, color="#333333",
            alpha=0.55, markeredgewidth=1.5, fillstyle="none", zorder=3)
    ax.annotate(
        f"{spawn_label}\nX={feet_inches(layout.spawn_x)}, Y={feet_inches(layout.spawn_y)}\n"
        f"heading {math.degrees(layout.spawn_heading_rad):.0f}\N{DEGREE SIGN}",
        (layout.spawn_x, layout.spawn_y),
        xytext=(layout.spawn_x, layout.width_m + 0.38),
        ha="center",
        va="bottom",
        fontsize=8,
        color="#555555",
        style="italic",
        arrowprops=dict(arrowstyle="->", color="#777777", linewidth=1.0),
    )
    dx, dy = 0.4 * math.cos(layout.spawn_heading_rad), 0.4 * math.sin(layout.spawn_heading_rad)
    ax.annotate("", xy=(layout.spawn_x + dx, layout.spawn_y + dy), xytext=(layout.spawn_x, layout.spawn_y),
                arrowprops=dict(arrowstyle="->", color="#333333", linewidth=1.5, alpha=0.55))

    # The sizes of the whole course
    ax.annotate(
        "", xy=(layout.length_m, -0.5), xytext=(0, -0.5),
        arrowprops=dict(arrowstyle="<->", color="black"),
    )
    ax.text(layout.length_m / 2, -0.7, feet_inches(layout.length_m),
            ha="center", fontsize=10, fontweight="bold")
    ax.annotate(
        "", xy=(-0.5, layout.width_m), xytext=(-0.5, 0),
        arrowprops=dict(arrowstyle="<->", color="black"),
    )
    ax.text(-0.7, layout.width_m / 2, feet_inches(layout.width_m),
            ha="center", fontsize=10, fontweight="bold", rotation=90)

    ax.set_xlim(-1.4, layout.length_m + 0.6)
    ax.set_ylim(-1.4, layout.width_m + 1.0)
    ax.set_aspect("equal")
    ax.set_title(title, fontsize=12, fontweight="bold")
    imperial_tick = FuncFormatter(lambda value, _pos: feet_inches(value))
    tick_step_ft = 1 if layout.length_m <= 3.5 else 2
    tick_step_m = tick_step_ft * 0.3048
    x_ticks = [i * tick_step_m for i in range(int(round(layout.length_m / tick_step_m)) + 1)]
    y_ticks = [i * tick_step_m for i in range(int(round(layout.width_m / tick_step_m)) + 1)]
    ax.set_xticks(x_ticks)
    ax.set_yticks(y_ticks)
    ax.xaxis.set_major_formatter(imperial_tick)
    ax.yaxis.set_major_formatter(imperial_tick)
    ax.set_xlabel("Along the course: feet / inches")
    ax.set_ylabel("Across the course: feet / inches")
    ax.grid(True, linestyle=":", alpha=0.4)

    legend_handles = [
        mpatches.Patch(facecolor="#eaf7ec", edgecolor="#888888",
                       label="Arena floor" if fixed_start else "Start anywhere here"),
        mpatches.Patch(facecolor="#fbeaea", edgecolor="#888888", label="Keep out (too close to a cone or the target)"),
    ] + [
        mpatches.Patch(color=_CONE_PALETTE[i % len(_CONE_PALETTE)], label=f"Cone #{i+1}")
        for i in range(len(layout.cones))
    ]
    ax.legend(
        handles=legend_handles, loc="upper left", bbox_to_anchor=(1.01, 1.0), fontsize=7,
        title="Cone colours are only labels\n(all the cones are identical)", title_fontsize=7,
        borderaxespad=0,
    )

    fig.tight_layout()
    fig.savefig(out_path, dpi=200, bbox_inches="tight")
    print(f"Saved {out_path}")


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--seed", type=_seed, default=0)
    choice = parser.add_mutually_exclusive_group()
    choice.add_argument("--hero", action="store_true", help="Use the fixed standard course")
    choice.add_argument("--mini", action="store_true", help="Use the fixed 10 by 6 ft mini course")
    parser.add_argument("--out", type=str, default="course_map.png")
    args = parser.parse_args()

    if args.mini:
        layout = build_mini_course()
        title = f"Cone course: mini build (10 ft x 6 ft, {len(layout.cones)} cones)"
    elif args.hero:
        layout, _cfg = build_hero_course(seed=args.seed)
        title = f"Cone course: standard build (20 ft x 12 ft, {len(layout.cones)} cones)"
    else:
        layout = generate_course(args.seed, CourseGeneratorCfg())
        title = f"Cone course: number {args.seed}"

    print_build_spec(layout, fixed_start=args.mini)
    spawn_label = "MINI SPAWN (fixed)" if args.mini else (
        "HERO SPAWN (reference)" if args.hero else "EXAMPLE SPAWN"
    )
    render_course_png(layout, args.out, title, fixed_start=args.mini, spawn_label=spawn_label)


if __name__ == "__main__":
    main()
