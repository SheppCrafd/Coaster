"""
navigator.py  --  the ONE rule-based path follower. The simulation and the robot both use it.

It plans a path with the A* search method over the rectangle of the room. The room size is
known and fixed (course.COURSE_LEN_X and COURSE_WID_Y). The planner treats an area around
each cone as blocked. It uses the cones that perception.py has recognised so far during the
run, not a secret list of where the cones really are. Then it steers along the path using
"pure pursuit": it aims at a point a short way ahead on the path.
Squares the sensor has not looked at yet are NOT assumed to be free. A square is only marked
blocked around a cone that has really been reported during this run. So the plan is only as
good as what has been seen. The promise is exactly this: the path avoids all the obstacles
recognised right now. The path is re-planned on every control step, as new cones are found
or the position estimate moves. A close-range safety layer (below) backs it up. That layer
reacts to the raw distance readings whatever perception has recognised. It is the safety net
for whatever perception missed, such as a cone hidden behind another cone, or an unclear
group of readings that was dropped.

Nothing here is secret apart from the rectangle of the room and the target. Those are fixed,
measured and taped down (see course.py). `sim/rl/eval.py` and `src/robot/policy_runner.py`
both call Navigator.action(x, y, yaw, cones, beam) with the SAME output from perception
and position-finding. So the robot works out exactly what the simulation scores.

It returns (v_norm, w_norm), each between -1 and 1: the forward speed and the turn speed.

IN SHORT (two paragraphs)
-------------------------
This file is the robot's driver. On every control step it is given three things: where the
robot thinks it is, the cones it has seen so far, and one fresh reading from the distance
sensor. It hands back how fast to drive forward and how fast to turn. It does this in three
layers. First it draws a map: the room is cut into 7 cm squares, and squares too close to a
seen cone or to a wall are marked blocked. Second it finds the shortest route to the goal
through the open squares (the A* search, explained in plain words above _astar below) and
steers toward a point 30 cm along that route, slowing down when it has to turn hard or is
close to the goal.

Third, a safety reflex can stop the plan from causing a collision. It ignores the map and
the position estimate and only looks at what the sensor has measured in the last moment. If
something is close in front or at a side, the robot slows; only a truly close return makes
it stop and turn away. Normal steering always stays with the mapped route to the goal. This
catches anything the map got wrong: a cone the robot has not recognised yet, or a position
estimate that has drifted. The whole plan is thrown away and made again from scratch on every
step, so a newly seen cone is planned around straight away. Every safety distance in this
file was widened after a real measured collision, and the comments next to each number say
which one.

A NOTE ON THE OUTPUT: v_norm is not a signed speed. -1 means "stopped" and +1 means "full
speed forward" (see the last line of action()). The robot never asks to reverse.
"""
from __future__ import annotations

import heapq
import math

try:                          # a plain import (sim/rl/eval.py adds src/robot to its search path)
    import course
    import footprint
except ImportError:            # an import as a package (src.robot.policy_runner)
    from . import course
    from . import footprint

_CELL = 0.07
# This was widened from 0.045, based on a measurement. A real collision happened with the
# robot only 12.5 cm from the centre of a cone that was known and mapped correctly. That is
# inside the 0.204 m keep-out that the old margin implied (cone radius + half the robot's
# width + 0.045). The shortfall was not a mapping mistake: that cone's tracked position
# matched the truth almost exactly. It was the ordinary error in position-finding and in
# following the path, which ate into a margin that had no spare room for it. A bigger pad
# buys that room back. The closest pair of known cones (0.625 m from centre to centre) still
# leaves a real, if narrow, gap at this value.
# It was widened again, based on another measurement. In one ultrasonic run, the robot's TRUE
# position was already inside the old 0.10 keep-out a full 15 control steps before the
# collision. It was not a last-moment corner cut. It was about 10 cm of position drift that
# built up over a long run (about 52 s). TrackingLocalizer's own confidence reading
# (1.00, meaning "healthy") did not flag it in time. This is a real risk of leftover drift that
# this rule-based method cannot fully rule out. (The small local search puts a firm limit on the
# error, in return for never reaching a wrong answer.) So the margin around each cone has to
# cover it.
_MARGIN = 0.156          # extra gap beyond the robot's half-width and the cone's radius. Chosen so the
                         # keep-out radius (28.6 cm) is halfway between the old one (34.2 cm: spin
                         # radius + 15 cm) and the tight one tried first (23.0 cm: half-width + 10 cm).
_LOOKAHEAD = 0.30
_V_CAP = 0.80
# The old gain reached full turn at only 30 degrees of path error. That makes a
# grid-path correction look like a sharp 90-degree pivot on the real robot.
# Normal path errors get a deliberately gentle correction; the close-range emergency
# reflex below can still command a full turn when a measured obstacle makes that necessary.
_W_GAIN = 0.25
_V_MAX = 0.15            # (0.15 m/s: today's LiDAR data was collected at it, Micah 2026-12-03) this MUST match src/robot/policy_runner.V_MAX and world2d.V_MAX
_SPEED_CAP_FLOOR = 0.85  # the speed limit that depends on position confidence never goes below this fraction

# --- close-range safety layer (drift cannot fool it: it reads the real beam, not the map) -- #
_BEAM_MAX_M = 12.0
_REACT_BINS = 36
_REACT_AGE = 60
_REACT_FWD_ARC = math.radians(30.0)
# These were widened from 0.26, 0.13 and 0.30, based on a measurement. A reaction distance
# that never changes quietly assumes the beam re-checks the gap often enough to react in
# time. A wide, slow-sweeping sensor does not. An ultrasonic collision can occur when the
# true gap shrank smoothly from 9 cm to 0 over a full second, and the safety layer never fired.
# The reason was that the direction towards the cone had not been freshly swept. More stand-off
# distance buys back that lost reaction time for both sensors. (The LiDAR already had room to spare.)
_REACT_SLOW_D = 0.40
_REACT_STOP_D = 0.20
# The map owns steering.  A side return is not proof that the planned route is wrong:
# on this course, a correctly mapped cone is often deliberately beside the robot while
# A* passes it.  Side readings therefore only reduce forward speed when they are close;
# they never replace the map's goal-directed turn.  The 15 cm escape below is still an
# unconditional stop-and-turn for a genuinely unsafe measurement.
_REACT_SIDE_SLOW_D = 0.20
# Absolute last-resort clearance. If a fresh return puts a wall or cone within this
# distance on the front, left, or right, forward motion is unsafe regardless of the map.
# Stop first, then turn toward the side with more measured room.
_REACT_ESCAPE_D = 0.15
_WALL_MARGIN = 0.11      # the planner keeps the robot this far away from every wall

_XMAX, _YMAX = course.COURSE_LEN_X, course.COURSE_WID_Y
_GX, _GY = course.GOAL_XY
# The 8 moves the path search may make from a square: (step across, step up, cost).
# A straight step costs 1. A diagonal step costs 1.41 (the square root of 2), because the
# diagonal of a square really is that much longer than its side.
_NB = ((1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
       (1, 1, 1.4142), (1, -1, 1.4142), (-1, 1, 1.4142), (-1, -1, 1.4142))


def _wrap(a: float) -> float:
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def _segment_distance(x, y, x0, y0, x1, y1):
    """Shortest distance from a grid-cell centre to one finite wall line."""
    dx, dy = x1 - x0, y1 - y0
    d2 = dx * dx + dy * dy
    if d2 <= 1e-12:
        return math.hypot(x - x0, y - y0)
    t = ((x - x0) * dx + (y - y0) * dy) / d2
    t = max(0.0, min(1.0, t))
    return math.hypot(x - (x0 + t * dx), y - (y0 + t * dy))


class _Grid:
    """A grid of squares showing which parts of the room are blocked. It covers the known
    rectangle of the room, a band of _WALL_MARGIN along the walls, and a grown-out area
    around whatever cones have been detected SO FAR during this run. It is rebuilt for every
    re-plan. That is cheap at this size (see Navigator.action)."""
    __slots__ = ("nx", "ny", "blocked")

    def __init__(self, cones, sensor: str, room_size=None, walls=()) -> None:
        length, width = room_size or (_XMAX, _YMAX)
        self.nx = max(2, int(length / _CELL) + 1)
        self.ny = max(2, int(width / _CELL) + 1)
        self.blocked = bytearray(self.nx * self.ny)
        for cx, cy, cr in cones:
            # The robot drives ALONG the route, so what must clear a cone is its half-width plus
            # a margin for drift and corner-cutting. (It used to be the full radius it sweeps
            # when spinning on the spot, 14 cm, plus a 15 cm margin: a 68 cm wide keep-out per
            # cone that closed real gaps on the mini course and sent A* the long way round; now 57 cm.
            # Turning on the spot right next to a cone is covered by the close-range reflex,
            # which stops it 15 cm from anything at its side and 20 cm ahead.)
            rad = cr + footprint.half_width(sensor) + _MARGIN
            r2 = rad * rad
            i0 = max(0, int((cx - rad) / _CELL)); i1 = min(self.nx - 1, int((cx + rad) / _CELL))
            j0 = max(0, int((cy - rad) / _CELL)); j1 = min(self.ny - 1, int((cy + rad) / _CELL))
            for i in range(i0, i1 + 1):
                gx = (i + 0.5) * _CELL
                for j in range(j0, j1 + 1):
                    gy = (j + 0.5) * _CELL
                    if (gx - cx) ** 2 + (gy - cy) ** 2 <= r2:
                        self.blocked[j * self.nx + i] = 1
        # The fitted course map supplies actual wall LINES, not raw range dots.  The fixed
        # rectangular boundary below still owns full body clearance (and its special target
        # end treatment).  These lines add the small measured alignment correction without
        # accidentally blocking the goal circle when the far wall is fitted a few cm inward.
        # This also supports future mapped interior walls with a normal planner margin.
        wall_pad = _WALL_MARGIN
        for x0, y0, x1, y1 in walls:
            ix0 = max(0, int(math.floor((min(x0, x1) - wall_pad) / _CELL)))
            ix1 = min(self.nx - 1, int(math.floor((max(x0, x1) + wall_pad) / _CELL)))
            iy0 = max(0, int(math.floor((min(y0, y1) - wall_pad) / _CELL)))
            iy1 = min(self.ny - 1, int(math.floor((max(y0, y1) + wall_pad) / _CELL)))
            for i in range(ix0, ix1 + 1):
                gx = (i + 0.5) * _CELL
                for j in range(iy0, iy1 + 1):
                    gy = (j + 0.5) * _CELL
                    if _segment_distance(gx, gy, x0, y0, x1, y1) <= wall_pad:
                        self.blocked[j * self.nx + i] = 1
        # The north, south and west walls get the full margin (drifting into one of them
        # counts as leaving the arena). The EAST wall gets only a band of half the
        # robot's width. The target sits 0.25 m from that wall, so a wide band there would
        # wall the target off and make the aim point fall short.
        wb = max(1, int(round(_WALL_MARGIN / _CELL)))
        eb = max(1, int(round((footprint.half_width(sensor) + 0.02) / _CELL)))
        for i in range(self.nx):
            for j in range(self.ny):
                if i < wb or i >= self.nx - eb or j < wb or j >= self.ny - wb:
                    self.blocked[j * self.nx + i] = 1

    def cell(self, x, y):
        return (min(self.nx - 1, max(0, int(x / _CELL))),
                min(self.ny - 1, max(0, int(y / _CELL))))

    def free(self, i, j):
        return 0 <= i < self.nx and 0 <= j < self.ny and not self.blocked[j * self.nx + i]

    def xy(self, i, j):
        return (i + 0.5) * _CELL, (j + 0.5) * _CELL


def _nearest_free(g, c):
    """Finds an open square near square `c`. It is used when the robot's own square (or the
    goal's) is blocked. That happens when the position estimate drifts a few cm into a
    cone's keep-out area: with no open square to start from, the search could not begin.
    It looks in growing squares around `c` (1 square out, then 2, up to 13) and returns the
    first open one it meets. That is close to the nearest, but not always exactly the
    nearest; with 7 cm squares the difference is at most one square."""
    ci, cj = c
    for rad in range(1, 14):
        for di in range(-rad, rad + 1):
            for dj in range(-rad, rad + 1):
                if g.free(ci + di, cj + dj):
                    return (ci + di, cj + dj)
    return None


# =========================================================================== #
#  HOW THE PATH IS FOUND (the "A*" search), IN PLAIN WORDS
# =========================================================================== #
#
#  IN TWO PARAGRAPHS
#  The planner lays a grid of 7 cm squares over the room. Each square is either open, or
#  blocked because it is too close to a cone or a wall. From any square the robot can step
#  to its 8 neighbours. A straight step costs 1 and a diagonal step costs 1.41, because a
#  diagonal is that much longer. A diagonal step is not allowed if it would clip the corner
#  of a blocked square. To find the shortest route, the planner keeps a to-do list of
#  squares and gives each one a score: the distance already walked to reach it, plus the
#  straight-line distance still left to the goal. Each round it takes the lowest-scoring
#  square and checks its neighbours. If it finds a cheaper way to reach a neighbour, it
#  records that cost and leaves a breadcrumb saying "I came from here". The straight-line
#  part pulls the search toward the goal instead of spreading out in every direction. That
#  guess can never be longer than the real route, so the first path that reaches the goal is
#  guaranteed to be the shortest.
#
#  When the goal comes off the list, the planner follows the breadcrumbs backward from the
#  goal to the robot, then flips that list to get the path. Two cases are handled
#  separately. If position drift puts the robot (or the goal) on a blocked square, the
#  planner first moves it to a nearby open one. If cones block every route, the robot aims
#  straight at the goal and relies on its close-range reflex not to hit anything. The grid is
#  only about 4,700 squares (88 x 53), so a full search is cheap. That lets the robot throw the old path
#  away and plan from scratch every control step, so any newly spotted cone or shifted
#  position estimate is part of the very next plan.
#
#  THE LONGER VERSION
#
#  The setup. The grid is like graph paper laid over the room (88 squares long and 53
#  wide). The robot stands on one square and the goal is on another. The job is to find the
#  shortest chain of open squares between them.
#
#  The moves. From any square the robot can step to any of the 8 squares around it:
#
#       ↖ ↑ ↗
#       ←   →
#       ↙ ↓ ↘
#
#  A straight step costs 1; a diagonal step costs 1.41 (see _NB above). One rule about
#  diagonals: a diagonal step is only allowed if BOTH squares beside it are open. Say the
#  robot R wants to step up-right, but the square above it is blocked:
#
#       ■ ?
#       R ·
#
#  The step is refused. The robot is not a dot: going corner to corner, its body would clip
#  the blocked square.
#
#  The main idea: explore the most promising square first. The planner keeps a to-do list
#  of squares it could explore next. Each square on the list gets a score:
#
#       score = distance walked to get here + straight-line distance still to go
#
#  The first part is known exactly: it is the sum of the steps taken to reach the square.
#  The second part is a guess: the distance to the goal as the crow flies, ignoring cones.
#  It is always an UNDER-guess, because no real path can be shorter than a straight line.
#  Why add the two together? Look at what each one does alone:
#    * Only "distance walked so far": the search spreads out evenly in every direction, like
#      a ripple in a pond. It is correct, but it wastes time exploring behind the robot.
#    * Only "distance still to go": it rushes straight at the goal. That is fast, but it can
#      get tricked into a dead end and give back a path that is not the shortest.
#  Adding them gets both: the search leans toward the goal, but it still takes a longer route
#  when the short one is blocked. Because the guess never overestimates, the first time the
#  goal comes off the list, the path to it is guaranteed to be the shortest.
#
#  One round, step by step:
#    1. Take the lowest-scoring square off the to-do list.
#    2. Is it the goal? If yes, stop: the path has been found.
#    3. If not, check each of its 8 neighbours:
#         - blocked, or off the edge of the grid? Skip it.
#         - a diagonal that clips a blocked square? Skip it.
#         - otherwise work out the walking cost to that neighbour THROUGH the current square.
#           If that is cheaper than any route found to it before, write down two things:
#           its new, cheaper walking cost, and a breadcrumb: "I got here from the current
#           square". Then put the neighbour on the to-do list with its score.
#    4. Repeat.
#
#  Getting the path out at the end. When the goal comes off the list, each square only knows
#  which square it came from, a single breadcrumb. So the planner starts at the goal and
#  follows the breadcrumbs backward: goal -> the square before it -> the one before that ->
#  ... -> the robot's square. Flip that list around and it is the path from robot to goal.
#
#  A tiny example (R = robot, G = goal, ■ = blocked):
#
#       · · · · ·
#       · ■ ■ ■ ·
#       R ■ · ■ G
#       · ■ · ■ ·
#       · · · · ·
#
#  The straight-line guess pulls the search toward G, so it first pushes right, into the
#  wall of blocks. Those squares are blocked, so nothing gets added there. The squares going
#  up and around, or down and around, now have the lowest scores, so the search spreads that
#  way. Going over the top and going under the bottom cost the same, and whichever reaches G
#  first wins. The pocket in the middle never gets explored past its edge, because it is a
#  dead end with nothing better to offer.
#
#  Two practical extras:
#    * If the robot or the goal is on a blocked square (drift can put the position estimate a
#      few cm inside a cone's keep-out area), the search would have nowhere to start. So
#      _nearest_free first moves it to an open square nearby.
#    * If no path exists at all (cones seal off the goal), this returns None. Navigator.action
#      then just aims straight at the goal, and the close-range reflex keeps it from hitting
#      anything.
#
#  Why it can afford to redo this every step: the grid is only about 4,700 squares (88 x 53), and the
#  score keeps the search heading toward the goal, so a full search takes a tiny fraction of
#  a control step.
# =========================================================================== #
def _astar(g, s, t):
    """Finds the shortest chain of open squares from square `s` (the robot) to square `t`
    (the goal). Returns a list of (x, y) points in metres, robot first, or None if no route
    exists. See the plain-words explanation just above."""
    # If the robot's or the goal's square is blocked (usually position drift), move it to a
    # nearby open square first, so the search has somewhere to start and finish.
    if not g.free(*s):
        s = _nearest_free(g, s)
    if not g.free(*t):
        t = _nearest_free(g, t)
    if s is None or t is None:
        return None
    # The to-do list. Each entry is (score, square). heapq keeps it arranged so that
    # heappop always hands back the entry with the LOWEST score.
    openq = [(0.0, s)]
    # The breadcrumbs: for each square, the square it was reached from. The start has none.
    came = {s: None}
    # The cheapest walking distance found so far to each square (in squares, not metres).
    gsc = {s: 0.0}
    while openq:
        # Take the most promising square off the to-do list.
        _, cur = heapq.heappop(openq)
        if cur == t:
            # Reached the goal: follow the breadcrumbs back to the start, then flip the list.
            path = []
            while cur is not None:
                path.append(g.xy(*cur))
                cur = came[cur]
            return path[::-1]
        ci, cj = cur
        for di, dj, cost in _NB:
            ni, nj = ci + di, cj + dj
            # Skip a neighbour that is blocked or off the grid.
            if not g.free(ni, nj):
                continue
            # Skip a diagonal step that would clip the corner of a blocked square: both
            # squares beside the diagonal must be open.
            if di and dj and (not g.free(ci + di, cj) or not g.free(ci, cj + dj)):
                continue
            # The walking distance to the neighbour if we go through the current square.
            ng = gsc[cur] + cost
            # Only keep it if it beats every earlier route to that neighbour (1e18 stands for
            # "no route found yet").
            if ng < gsc.get((ni, nj), 1e18):
                gsc[(ni, nj)] = ng
                came[(ni, nj)] = cur          # the breadcrumb: "I came from cur"
                # Score = distance walked + straight-line distance still to go.
                heapq.heappush(openq, (ng + math.hypot(ni - t[0], nj - t[1]), (ni, nj)))
    # The to-do list ran out without reaching the goal: no route exists.
    return None


class Navigator:
    """Make one per run. Call new_episode() to reset it. action(x, y, yaw, cones, beam)
    returns (v_norm, w_norm). `cones` is a list of (x, y, radius) in the ROOM frame. It holds
    everything that perception.py and the position-finding step have detected so far during
    this run. The list only grows. A cone that has been seen with confidence stays on the map.

    `want_relocalize` is kept as an attribute that is always False, with an
    empty relocalize_done(), only so that older code that uses it needs no changes. A
    whole new position search part-way through a run was measured to make things WORSE
    Drift is handled by the _WALL_MARGIN band,
    the close-range safety layer, and the continuous TrackingLocalizer."""

    def __init__(self, sensor: str, room_size=None, goal_xy=None):
        self._sensor = sensor
        self._room_size = room_size or (_XMAX, _YMAX)
        self._goal_xy = goal_xy or (_GX, _GY)
        self._path = None
        self._grid = None
        self._grid_key = None
        self._carrot = None
        self._escape_dir = None
        self._clr = [_BEAM_MAX_M] * _REACT_BINS
        self._age = [10 ** 6] * _REACT_BINS
        self.want_relocalize = False
        self._relocalized = False

    def plan_view(self) -> dict | None:
        """What the planner is thinking, for RANGE 3D: the grid of blocked squares (sent with a
        key that changes only when the grid does), the route A* picked through it, and the carrot
        the robot is steering at."""
        if self._grid is None or self._path is None:
            return None
        g = self._grid
        if getattr(self, "_grid_view", None) is None:
            self._grid_view = {"key": f"{g.nx}x{g.ny}:{hash(self._grid_key) & 0xffffffff:x}",
                               "cell": _CELL, "nx": g.nx, "ny": g.ny,
                               "blocked": [k for k, b in enumerate(g.blocked) if b]}
        return {"grid": self._grid_view,
                "path": [[round(px, 3), round(py, 3)] for px, py in self._path],
                "carrot": [round(self._carrot[0], 3), round(self._carrot[1], 3)] if self._carrot else None}

    def new_episode(self):
        self._path = None
        self._grid = None
        self._grid_key = None
        self._carrot = None
        self._escape_dir = None
        self._clr = [_BEAM_MAX_M] * _REACT_BINS
        self._age = [10 ** 6] * _REACT_BINS
        self.want_relocalize = False
        self._relocalized = False

    def relocalize_done(self):
        self.want_relocalize = False
        self._relocalized = True

    def _feed_beam(self, b_deg, r_cm):
        """The reflex's short memory. The circle around the robot is cut into 36 slices of 10
        degrees. Each slice remembers the latest distance seen in that direction, and how
        many steps ago it was seen. A slice not refreshed for _REACT_AGE steps is forgotten
        (treated as "nothing there"), so an old reading cannot keep the robot frozen."""
        # Every slice gets one step older; slices that are too old are cleared.
        for i in range(_REACT_BINS):
            self._age[i] += 1
            if self._age[i] > _REACT_AGE:
                self._clr[i] = _BEAM_MAX_M
        r_m = min(r_cm / 100.0, _BEAM_MAX_M)
        if r_m >= _BEAM_MAX_M - 0.05:
            return                       # "no echo": nothing to remember
        # Work out which 10-degree slice this direction falls in, and store the reading there.
        idx =int((_wrap(math.radians(b_deg)) + math.pi) / (2.0 * math.pi) * _REACT_BINS) % _REACT_BINS
        self._clr[idx] = r_m
        self._age[idx] = 0

    def _arc_min(self, lo, hi):
        """The closest fresh reading in the directions from `lo` to `hi` (radians, 0 = straight
        ahead, positive = left). Returns _BEAM_MAX_M if nothing fresh was seen there."""
        best = _BEAM_MAX_M
        for i in range(_REACT_BINS):
            br = -math.pi + (i + 0.5) * (2.0 * math.pi / _REACT_BINS)
            if lo <= br <= hi and self._age[i] <= _REACT_AGE:
                best = min(best, self._clr[i])
        return best

    def action(self, x, y, yaw, cones=(), walls=(), beam=None, speed_cap=1.0):
        """`speed_cap` is between _SPEED_CAP_FLOOR and 1.0 (see localize.speed_cap_from_conf).
        `cones` and `walls` are fitted circles and line segments in the room frame.  The grid
        may be empty early in a run; its fixed room boundary and close-range safety layer then
        still keep the robot away from anything not yet mapped."""
        if beam is not None:
            self._feed_beam(beam[0], beam[1])



        # Rebuild the grid of blocked squares only when the set of detected cones has really
        # changed (a cheap check). Re-plan the path from the CURRENT position on every step
        # regardless. The grid is small (88 x 53 squares), so a fresh plan every step
        # costs almost nothing. The point of the promise is to plan against the newest set of
        # obstacles, not an old saved one.
        # `key` is a short fingerprint of the cone list (positions rounded to the cm). If it
        # matches last step's, the map of blocked squares is reused.
        key = (tuple(sorted((round(cx, 2), round(cy, 2), round(cr, 2))
                            for cx, cy, cr in cones)),
               tuple(sorted((round(x0, 2), round(y0, 2), round(x1, 2), round(y1, 2))
                            for x0, y0, x1, y1 in walls)))
        if key != self._grid_key or self._grid is None:
            self._grid = _Grid(cones, self._sensor, self._room_size, walls=walls)
            self._grid_key = key
            self._grid_view = None
        gx, gy = self._goal_xy
        self._path = _astar(self._grid, self._grid.cell(x, y), self._grid.cell(gx, gy)) \
            or [(gx, gy)]

        # --- Steering along the path ("pure pursuit"). In plain words: pick a point a little
        # way ahead on the path, like a carrot held in front of a donkey, and turn toward it.
        # Chasing a point 30 cm ahead, instead of the very next square, smooths out the
        # grid's zig-zags and stops the robot from wobbling.
        dg = math.hypot(gx - x, gy - y)            # straight-line distance to the goal
        carrot = (gx, gy)                          # close to the goal, just aim at the goal itself
        if dg >= _LOOKAHEAD:
            # Walk along the path from the robot and take the first point 30 cm or more away.
            for px, py in self._path:
                if math.hypot(px - x, py - y) >= _LOOKAHEAD:
                    carrot = (px, py)
                    break
        self._carrot = carrot

        # How far off the robot's heading is from the direction of the carrot (radians;
        # positive means the carrot is to the left).
        err = _wrap(math.atan2(carrot[1] - y, carrot[0] - x) - yaw)
        # Turn rate: bigger error, harder turn, capped at full turn.
        w_norm = max(-1.0, min(1.0, _W_GAIN * err))
        # Forward speed: full when facing the carrot, down to 22% when facing well away from
        # it. So the robot turns first instead of driving off in a wide circle.
        align = max(0.0, math.cos(err)) ** 1.5
        v = _V_MAX * _V_CAP * (0.22 + 0.78 * align)
        # Ease off inside 0.55 m of the goal so it does not overshoot.
        if dg < 0.55:
            v *= max(0.12, dg / 0.55)
        # Slow down a little when the position estimate is less certain (never below 85%).
        v *= max(_SPEED_CAP_FLOOR, min(1.0, speed_cap))

        # --- the close-range safety layer overrides the plan. It uses the real beam
        # geometry, so position drift cannot fool it, and neither can a cone that perception
        # missed or recognised late. --- #
        #   * Something within 40 cm ahead (within 30 degrees of straight on): slow down,
        #     reaching a full stop at 20 cm.
        #   * Something within 20 cm at a side (10 to 80 degrees left or right): reduce
        #     forward speed, but leave steering to the mapped A* route.
        #   * Something within 15 cm on any monitored side: stop and turn on the spot toward
        #     the more open side. This covers a wall or cone beside the robot as well as ahead.
        #   * Otherwise, something within 20 cm ahead: stop and turn on the spot toward the
        #     more open side.
        d_ahead = self._arc_min(-_REACT_FWD_ARC, _REACT_FWD_ARC)
        if d_ahead < _REACT_SLOW_D:
            v *= max(0.0, (d_ahead - _REACT_STOP_D) / (_REACT_SLOW_D - _REACT_STOP_D))
        d_left = self._arc_min(math.radians(10.0), math.radians(80.0))
        d_right = self._arc_min(math.radians(-80.0), math.radians(-10.0))
        d_side = min(d_left, d_right)
        if d_side < _REACT_SIDE_SLOW_D:
            v *= max(0.0, (d_side - _REACT_ESCAPE_D) /
                     (_REACT_SIDE_SLOW_D - _REACT_ESCAPE_D))
        # Once an escape turn starts, keep turning the SAME way until it is over. Choosing the more
        # open side afresh every step made a wide-beam sensor (whose two sides swap as the head
        # sweeps) flip left-right-left on the spot and never get out (real ultrasonic run, 2026-12-02).
        escaping = min(d_ahead, d_left, d_right) <= _REACT_ESCAPE_D or d_ahead < _REACT_STOP_D
        if escaping:
            if self._escape_dir is None:
                self._escape_dir = 1.0 if d_left >= d_right else -1.0
            v = 0.0
            w_norm = self._escape_dir
        else:
            self._escape_dir = None

        # Turn the speed (0 to _V_MAX m/s) into the -1..+1 range the motors code expects:
        # -1 = stopped, +1 = full speed. (policy_runner turns it back with (a + 1) / 2 * V_MAX.)
        v_norm = max(-1.0, min(1.0, (v / _V_MAX) * 2.0 - 1.0))
        return float(v_norm), float(w_norm)
