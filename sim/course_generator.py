"""
A generator that makes cone courses by computer.

It uses plain numpy only. It does not need any robot-simulation program. So it can be tested
on its own, and the same generator can be used by the simulation and by any other tool (for
example previews of courses, or lists of unseen course numbers for testing).

"About 1,000,000 generated courses" does not mean one million saved files. It is the range of
course numbers ("seeds") this generator accepts. A course is fully decided by one whole number, so
"make course number k" just means generate_course(seed=k, cfg). Everything about a course (the
size of the open area, the number, position, size and shape of the cones, the position of the
target, and the robot's start position) is drawn once from that number and never changes. It is
decided once, when the course is made. It is not changed from moment to moment.

How the numbers are used:
  seeds [0, TRAIN_SEED_UPPER)              -> the main pool (the standard course is seed 0)
  seeds [TRAIN_SEED_UPPER, TOTAL_SEEDS)     -> layouts held back for the --course heldout stress test
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np

TOTAL_SEEDS = 1_000_000
TRAIN_SEED_UPPER = 900_000  # course numbers at or above this are the held-back stress-test layouts

MIN_OPEN_AREA_SQM = 9.2903  # 100 square feet: the smallest open area allowed

CONE_SHAPES = ("cone", "pylon", "barrel")
# One shared range of (radius in m, height in m) applies to every generated cone, whatever its
# shape label. The shape is now only a label for variety (see _generate_candidate), not a separate
# size range for each shape. The range was set by the project owner: 0.25 to 2 ft tall (0.0762 to
# 0.6096 m), and 0.125 to 1 ft across, which is 0.0625 to 0.5 ft in radius (0.01905 to 0.1524 m).
# It is wide on purpose, from a small stub the size of a pylon up to a tall drum.
CONE_SIZE_RANGE_M = {"radius": (0.01905, 0.1524), "height": (0.0762, 0.6096)}


@dataclass
class CourseGeneratorCfg:
    """The settings you can change. The default values always meet MIN_OPEN_AREA_SQM."""

    width_range_m: tuple[float, float] = (3.5, 6.0)
    length_range_m: tuple[float, float] = (3.5, 7.0)
    num_cones_range: tuple[int, int] = (6, 14)

    # Cones are scattered at random, each on its own, across the whole open area (there is no
    # fixed lane or slalom pattern). The only thing that keeps them apart is a minimum distance
    # between cone centres (min_cone_spacing_m). A spot that is too close is rejected and tried
    # again, so two cones can never land on top of each other. The distance is kept modest compared
    # with num_cones_range, so that a busy draw of 14 cones in a small course still has room for all of them.
    cone_wall_margin_m: float = 0.3
    min_cone_spacing_m: float = 0.5
    max_placement_attempts_per_cone: int = 200

    goal_radius_m: float = 0.35
    # The radius of a circle around the whole robot, used to keep a safe gap. The base plate
    # reaches about +/-0.10 m, and the wheels sit 117.6 mm from the centre at the closest,
    # so 0.16 m covers the robot's real outline. A safety margin of 0.04 m is added below
    # (robot_clearance_margin_m). It allows for the robot's paths as it approaches, not just for
    # overlap when it is standing still.
    robot_radius_m: float = 0.16
    robot_clearance_margin_m: float = 0.04

    reachability_grid_resolution_m: float = 0.05
    max_generation_attempts: int = 64


@dataclass
class ConeSpec:
    x: float
    y: float
    radius: float
    height: float
    shape: str


@dataclass
class CourseLayout:
    seed: int
    width_m: float
    length_m: float  # +X is the direction of travel: the start is near x=0, and the target is near x=length_m
    cones: list[ConeSpec] = field(default_factory=list)
    goal_x: float = 0.0
    goal_y: float = 0.0
    goal_radius_m: float = 0.35
    spawn_x: float = 0.0
    spawn_y: float = 0.0
    spawn_heading_rad: float = 0.0  # the direction only. The robot always starts flat on the floor

    @property
    def bounds(self) -> tuple[float, float, float, float]:
        """(xmin, xmax, ymin, ymax), where x runs along the length (the direction of travel) and y runs across the width."""
        return (0.0, self.length_m, 0.0, self.width_m)

    @property
    def area_sqm(self) -> float:
        return self.width_m * self.length_m


class CourseGenerationError(RuntimeError):
    """Raised when max_generation_attempts runs out without finding a valid layout."""


def generate_course(seed: int, cfg: CourseGeneratorCfg | None = None) -> CourseLayout:
    # cfg defaults to None, not to CourseGeneratorCfg() directly. A default value that can be
    # changed in place is made ONCE when the file is loaded, and then shared by every call that
    # does not pass cfg. (A code checker found this; reading the code did not.) Every real call
    # in this project already passes cfg, so this was a trap waiting to be sprung, not a bug.
    # Nothing here changes cfg in place. But a later change that did would quietly spoil unrelated
    # calls. The standard fix is to make a fresh one on each call.
    if cfg is None:
        cfg = CourseGeneratorCfg()
    rng = np.random.default_rng(seed)
    for _ in range(cfg.max_generation_attempts):
        layout = _generate_candidate(seed, rng, cfg)
        ok, _reason = validate_layout(layout, cfg)
        if ok:
            return layout
    raise CourseGenerationError(
        f"seed={seed}: no valid course found in {cfg.max_generation_attempts} attempts"
    )


def _generate_candidate(seed: int, rng: np.random.Generator, cfg: CourseGeneratorCfg) -> CourseLayout:
    width = rng.uniform(*cfg.width_range_m)
    length = rng.uniform(*cfg.length_range_m)
    # The width and length ranges are chosen so that even their smallest product clears
    # MIN_OPEN_AREA_SQM. We check it anyway, instead of trusting that the settings were edited correctly.
    assert width * length >= MIN_OPEN_AREA_SQM, (
        f"width_range_m/length_range_m can produce {width * length:.2f} sqm < "
        f"required {MIN_OPEN_AREA_SQM:.2f} sqm -- widen the ranges"
    )

    num_cones = int(rng.integers(cfg.num_cones_range[0], cfg.num_cones_range[1] + 1))
    margin = 0.5  # keep the target end clear of the last cone

    # The target is the one thing that does NOT change from course to course. It is always at
    # the far end, in the middle of the width. Keeping it fixed however the cones and the start
    # are redrawn is a deliberate choice. It matches the physical standard course: you paint
    # the target once, for good, and only the cones and the robot's start change between runs.
    goal_x = length - margin * 0.5
    goal_y = width / 2.0

    # The cones are scattered at random, each on its own, across the whole open area, with no
    # fixed lane or slalom pattern. Each cone's spot is checked against every cone already placed
    # in *this* attempt (at least min_cone_spacing_m apart, centre to centre), and a spot that is too
    # close is rejected. So a fully random scatter cannot stack cones on top of each other. The
    # spot is NOT checked here against the start or the target. That is validate_layout's job, done
    # on the whole attempt. If it fails, generate_course() tries again with a new attempt made from
    # the same course number. That is the same retry loop as for every other rejection in this
    # generator, not a special case. If a cone cannot find a free spot within
    # max_placement_attempts_per_cone (many cones in a small course), placing stops early with
    # fewer cones, instead of overlapping one. validate_layout still runs on whatever was placed.
    cones: list[ConeSpec] = []
    for _ in range(num_cones):
        shape = CONE_SHAPES[rng.integers(0, len(CONE_SHAPES))]
        radius = rng.uniform(*CONE_SIZE_RANGE_M["radius"])
        height = rng.uniform(*CONE_SIZE_RANGE_M["height"])

        for _attempt in range(cfg.max_placement_attempts_per_cone):
            cx = float(rng.uniform(cfg.cone_wall_margin_m + radius, length - cfg.cone_wall_margin_m - radius))
            cy = float(rng.uniform(cfg.cone_wall_margin_m + radius, width - cfg.cone_wall_margin_m - radius))
            if all(math.hypot(cx - o.x, cy - o.y) >= cfg.min_cone_spacing_m for o in cones):
                cones.append(ConeSpec(x=cx, y=cy, radius=radius, height=height, shape=shape))
                break
        # Otherwise the cone did not fit, so move on. That gives fewer cones than asked for, never two stacked together

    # The start can be anywhere in the open area, not just at one fixed spot near a wall. That
    # matches the original task description (the robot's start (x, y) is decided once, when the course
    # is made), which a fixed start formula did not really meet. The spot is drawn evenly across the
    # whole course. The checks in validate_layout below (start against the cones, start against the
    # target, and whether the target can be reached) reject anything that lands too close to an
    # obstacle or cuts off the target. generate_course() just draws a new attempt when that
    # happens, in the same retry loop as everything else.
    wall_margin = cfg.robot_radius_m + cfg.robot_clearance_margin_m
    spawn_x = float(rng.uniform(wall_margin, length - wall_margin))
    spawn_y = float(rng.uniform(wall_margin, width - wall_margin))
    # The direction can be anywhere in the full circle. The start is no longer fixed near one
    # wall facing the target, so there is no "roughly towards the target" direction to centre on.
    # The robot sits flat at the start either way. Only the direction it faces changes, never any tilt.
    spawn_heading = float(rng.uniform(-math.pi, math.pi))

    return CourseLayout(
        seed=seed,
        width_m=width,
        length_m=length,
        cones=cones,
        goal_x=goal_x,
        goal_y=goal_y,
        goal_radius_m=cfg.goal_radius_m,
        spawn_x=spawn_x,
        spawn_y=spawn_y,
        spawn_heading_rad=spawn_heading,
    )


def validate_layout(layout: CourseLayout, cfg: CourseGeneratorCfg) -> tuple[bool, str]:
    """Three safety checks for the start of a run. Returns (ok, the reason if not)."""
    if layout.area_sqm < MIN_OPEN_AREA_SQM:
        return False, f"area {layout.area_sqm:.2f} sqm below {MIN_OPEN_AREA_SQM:.2f} sqm minimum"

    clearance = cfg.robot_radius_m + cfg.robot_clearance_margin_m

    for cone in layout.cones:
        d = math.hypot(layout.spawn_x - cone.x, layout.spawn_y - cone.y)
        if d < clearance + cone.radius:
            return False, f"spawn overlaps cone at ({cone.x:.2f}, {cone.y:.2f})"

    d_goal = math.hypot(layout.spawn_x - layout.goal_x, layout.spawn_y - layout.goal_y)
    if d_goal < layout.goal_radius_m + clearance:
        return False, "spawn overlaps goal area"

    if not _goal_reachable(layout, cfg):
        return False, "goal unreachable from spawn given cone placement"

    return True, ""


def _goal_reachable(layout: CourseLayout, cfg: CourseGeneratorCfg) -> bool:
    """
    Spreads out over a grid of squares from the start to the target ("flood fill"), treating
    each cone (plus the robot's clearance) as a blocked disc. It catches one case in particular:
    moving the cones around at random can block the only path to the target, even when the
    standard, unmoved arrangement could be solved.

    The grid axes follow the same convention as ConeSpec and CourseLayout. Index `u` runs along
    the length, the direction of travel (cone.x, spawn_x, goal_x). Index `v` runs across the width
    (cone.y, spawn_y, goal_y). It matters to keep u and v strictly paired with x and y here. An
    earlier version of this function built the grid with the width and length swapped relative to
    cone.x and cone.y. It then quietly checked the path against the wrong sizes whenever the width
    and length were different. It was caught by testing it on real generated layouts, not by reading the code.
    """
    res = cfg.reachability_grid_resolution_m
    clearance = cfg.robot_radius_m + cfg.robot_clearance_margin_m

    nu = max(2, int(math.ceil(layout.length_m / res)))  # along the length (x)
    nv = max(2, int(math.ceil(layout.width_m / res)))  # across the width (y)

    us = (np.arange(nu) + 0.5) * (layout.length_m / nu)
    vs = (np.arange(nv) + 0.5) * (layout.width_m / nv)
    gu, gv = np.meshgrid(us, vs, indexing="ij")  # gu is like x (along the length), gv is like y (across the width)

    blocked = np.zeros((nu, nv), dtype=bool)
    for cone in layout.cones:
        blocked |= (gu - cone.x) ** 2 + (gv - cone.y) ** 2 < (cone.radius + clearance) ** 2

    def to_cell(x: float, y: float) -> tuple[int, int]:
        iu = int(np.clip(x / (layout.length_m / nu), 0, nu - 1))
        iv = int(np.clip(y / (layout.width_m / nv), 0, nv - 1))
        return iu, iv

    start = to_cell(layout.spawn_x, layout.spawn_y)
    goal_cell = to_cell(layout.goal_x, layout.goal_y)
    if blocked[start] or blocked[goal_cell]:
        return False

    visited = np.zeros_like(blocked)
    stack = [start]
    visited[start] = True
    while stack:
        cu, cv = stack.pop()
        if (cu, cv) == goal_cell:
            return True
        for du, dv in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            nu_, nv_ = cu + du, cv + dv
            if 0 <= nu_ < nu and 0 <= nv_ < nv and not visited[nu_, nv_] and not blocked[nu_, nv_]:
                visited[nu_, nv_] = True
                stack.append((nu_, nv_))
    return False
