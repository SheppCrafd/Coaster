"""
perception.py  --  tells walls from cones in one scan from a spinning sensor.

Input: a list of (direction in degrees, distance in cm) readings, all taken from ONE
fixed spot. The robot has not moved between the readings. That is true while the robot
stands still at the start (the position-finding turn in SpinLocalizer), and for the short
windows the continuous tracker re-checks while driving. Over such a short window the
robot moves so little that treating it as a fixed spot does not spoil the shape test.

It sorts each unbroken run of readings into one of three kinds:
  WALL -- long, wide in angle, and flat (a straight line fits it well).
  CONE -- a short arc. Its width matches the real, known width of a cone (a fixed size
          from the build, not a position), and it bulges closer than a straight line
          would (a circle fits it better than a line).
  (dropped) -- neither. For example a half-hidden group of readings, or a join in the scan.
          The planner only plans around obstacles it is confident about. The navigator's
          close-range safety layer (navigator.py, _REACT_*) catches whatever is dropped here.

This uses plain geometry only. It uses no true positions and nothing the robot
could not know. It behaves the same in the simulation and on the robot, because the
readings have the same shape in both: (direction in degrees, distance in cm).

IN SHORT (two paragraphs)
-------------------------
The sensor gives one reading at a time: "in this direction, something is this far away".
Turn each reading into a dot on the floor around the robot and you get a rough picture of
the room: long straight rows of dots where the walls are, and small curved clumps where the
cones are. This file sorts the dots. First it splits them into groups wherever there is a
gap in direction or a sudden jump in distance, because a jump means the beam has moved from
one object to another. Then it asks two questions of each group: how well does a straight
line fit it, and how well does a circle fit it? A group that is flat, or very wide, is a
wall. A group that is a small arc, about as wide as a real cone, and fits a circle better
than a line, is a cone, and the circle gives its centre and size. Anything else is left
unlabelled rather than guessed at.

ConeMap keeps the cones found during a run. It collects the latest 25 readings, sorts them as
above, and turns each cone it finds into a position in the room. A brand-new cone has to be
found 3 times before the planner is told about it, so one noisy blip does not become a fake
obstacle that the robot detours around for the rest of the run. Cones from the known course
map are trusted from the start, and their positions are locked: later sightings only make
the robot more sure of them, never move them. A sighting right next to a wall is thrown
away, because real cones are never placed that close and wall corners often look like
cones.
"""
from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass

# A cone's physical size is a KNOWN fixed number from the build (about 4 in or 0.1016 m
# across, which is course.CONE_RADIUS_M*2). Knowing the size is not the same as knowing
# WHERE the cones are. The limits are generous. They cover the simulation's random cone
# sizes (course_generator.CONE_SIZE_RANGE_M: radius 0.019 to 0.152 m), and the error in
# estimating the length of an arc.
CONE_DIAM_MIN_M = 0.03
CONE_DIAM_MAX_M = 0.34

_NO_ECHO_CM = 1199.5       # obs_spec.BEAM_MAX_M (12.0 m) * 100 - 0.5. This is a "nothing there" reading,
                          # NOT a real surface. If it stayed in the data, it would either fit
                          # neither shape (a constant distance at changing directions is a circle
                          # around the sensor, not a wall) or, worse, split a real wall in two when
                          # a short dropout interrupted it mid-scan. So it is removed before the
                          # readings are grouped.

_BEARING_GAP_DEG = 8.0     # start a new group when the direction jumps by this much (a dropout)
_RANGE_JUMP_M = 0.25       # start a new group when the distance jumps by this much
_MIN_CLUSTER_PTS = 3
_LINE_RESID_MAX = 0.02     # metres, root-mean-square. At or below this, a group is flat like a wall
_CIRCLE_RESID_MAX = 0.02   # metres, root-mean-square. At or below this, a group fits a circle
_MAX_CONE_ARC_DEG = 55.0   # a cone is always a small slice of the view


@dataclass
class Cone:
    x: float
    y: float
    radius: float


@dataclass
class WallSeg:
    p1: tuple[float, float]
    p2: tuple[float, float]


def _angdiff_deg(a: float, b: float) -> float:
    return (a - b + 180.0) % 360.0 - 180.0


def _to_xy(bearing_deg: float, range_m: float) -> tuple[float, float]:
    a = math.radians(bearing_deg)
    return range_m * math.cos(a), range_m * math.sin(a)


def _line_fit_resid(pts) -> float:
    """Fits a straight line to the points (total least squares) and returns how far the
    points sit from it, as a root-mean-square distance across the line.

    In plain words: it lays the best possible straight ruler through the dots and returns
    the typical distance from a dot to the ruler. A small number (about 2 cm or less) means
    the dots really lie on a line, which is what a wall looks like. "Total" means it measures
    the distance straight across the line, so a wall at any angle is treated the same."""
    # Find the middle of the dots, then the direction in which they are most spread out.
    # That direction is the line. (theta is that direction; nx, ny point straight across it.)
    n = len(pts)
    mx = sum(p[0] for p in pts) / n
    my = sum(p[1] for p in pts) / n
    sxx = sum((p[0] - mx) ** 2 for p in pts)
    syy = sum((p[1] - my) ** 2 for p in pts)
    sxy = sum((p[0] - mx) * (p[1] - my) for p in pts)
    theta = 0.5 * math.atan2(2.0 * sxy, sxx - syy)
    nx, ny = -math.sin(theta), math.cos(theta)
    # Average the squared distance of each dot across the line, then take the square root.
    resid2 =sum(((p[0] - mx) * nx + (p[1] - my) * ny) ** 2 for p in pts)
    return math.sqrt(resid2 / n)


def _circle_fit(pts):
    """Fits a circle to the points (the Kasa method). Returns (centre_x, centre_y, radius,
    root-mean-square error), or None if the points cannot define a circle.

    In plain words: it finds the circle that passes as close as possible to all the dots,
    and returns its centre, its radius, and the typical distance from a dot to the circle.
    The sensor only sees the near side of a cone, a short arc, but that arc is enough to
    work out where the whole circle's centre is. The "Kasa method" is one quick way to do
    this with a small fixed sum, no trial and error. It returns None when the dots lie on a
    perfect straight line, because no circle fits that."""
    # Measure every dot from the middle of the group (u, v), add up a few products of those
    # numbers, and solve two equations for the centre's offset (uc, vc).
    n = len(pts)
    mx = sum(p[0] for p in pts) / n
    my = sum(p[1] for p in pts) / n
    u = [p[0] - mx for p in pts]
    v = [p[1] - my for p in pts]
    suu = sum(a * a for a in u)
    svv = sum(a * a for a in v)
    suv = sum(a * b for a, b in zip(u, v))
    suuu = sum(a ** 3 for a in u)
    svvv = sum(a ** 3 for a in v)
    suvv = sum(a * b * b for a, b in zip(u, v))
    svuu = sum(b * a * a for a, b in zip(u, v))
    rhs_u = 0.5 * (suuu + suvv)
    rhs_v = 0.5 * (svvv + svuu)
    det = suu * svv - suv * suv
    if abs(det) < 1e-12:
        return None
    uc = (rhs_u * svv - rhs_v * suv) / det
    vc = (suu * rhs_v - suv * rhs_u) / det
    cx, cy = mx + uc, my + vc
    # The radius is the typical distance from the centre to the dots; the error is how far
    # the dots stray from that radius.
    r = math.sqrt(sum((p[0] - cx) ** 2 + (p[1] - cy) ** 2 for p in pts) / n)
    resid2 = sum((math.hypot(p[0] - cx, p[1] - cy) - r) ** 2 for p in pts)
    return cx, cy, r, math.sqrt(resid2 / n)


def cluster(samples):
    """Splits a scan into groups of neighbouring readings. `samples` is a list of
    (direction in degrees, distance in cm), in any order. It returns a list of groups. Each
    group is a list of (direction in degrees, distance in metres, original index).

    Sorting by `direction % 360` alone does NOT walk around the circle correctly for a
    group that crosses the 0/360 line. For example, directions 358, 359, 0, 1, 2 would sort
    as [0, 1, 2, 358, 359], which are far apart as numbers but one unbroken arc in reality.
    The fix: find the single LARGEST gap anywhere in the full circle of readings, and cut
    the circle there instead of at 0 degrees. The largest gap is bound to fall in empty
    space, because a real obstacle is exactly where the readings are close together. After
    that cut, every pair of neighbours in the list really is neighbours in space. So a plain
    forward pass, looking for gaps bigger than _BEARING_GAP_DEG, finds every real group
    boundary with no special case for the 0/360 line."""
    # Throw out "no echo" readings, then sort the rest by direction around the circle.
    valid = [i for i in range(len(samples)) if samples[i][1] < _NO_ECHO_CM]
    order = sorted(valid, key=lambda i: samples[i][0] % 360.0)
    pts = [(samples[i][0] % 360.0, samples[i][1] / 100.0, i) for i in order]
    n = len(pts)
    if n == 0:
        return []
    if n == 1:
        return [pts]
    gaps = [pts[i + 1][0] - pts[i][0] for i in range(n - 1)]
    gaps.append(360.0 - pts[-1][0] + pts[0][0])          # the gap that wraps round, at index n-1
    cut = max(range(n), key=lambda i: gaps[i])            # the biggest gap ends right after `cut`
    rot = pts[cut + 1:] + pts[:cut + 1]

    # Walk around the circle once. Start a new group whenever the direction jumps by more
    # than 8 degrees (a gap with nothing in it) or the distance jumps by more than 25 cm (the
    # beam moved from one object to another, such as from a cone to the wall behind it).
    clusters, cur = [], [rot[0]]
    prev_mod = rot[0][0]
    for i in range(1, len(rot)):
        b, r, idx = rot[i]
        d = b - prev_mod
        if d < 0.0:
            d += 360.0                                    # can only happen right at the cut (index 0 of rot)
        pr = cur[-1][1]
        if d > _BEARING_GAP_DEG or abs(r - pr) > _RANGE_JUMP_M:
            clusters.append(cur)
            cur = [(b, r, idx)]
        else:
            cur.append((b, r, idx))
        prev_mod = b
    clusters.append(cur)
    return clusters


def classify_scan(samples):
    """Returns (walls: list[WallSeg], cones: list[Cone], labels: list[str]).

    The wall and cone positions are in the scan's own frame (centred on the robot).
    `labels` lines up with the INPUT `samples`: each reading is "wall", "cone" or
    "unknown". Callers use it to keep only the wall readings when they match a scan
    against the map to find the robot's position."""
    labels = ["unknown"] * len(samples)
    walls, cones = [], []
    for cl in cluster(samples):
        if len(cl) < _MIN_CLUSTER_PTS:
            continue
        pts = [_to_xy(b, r) for b, r, _ in cl]
        idxs = [i for _, _, i in cl]
        # Unwrap the directions before measuring how wide the group is. Neighbouring
        # readings in `cl` are always close in angle (that is how cluster() grouped them).
        # But a group that crosses the 0/360 line has a first and last direction that are far
        # apart as numbers (such as 0.2 and 359.8), even though the real arc is a few degrees
        # wide. Adding up the small steps between neighbours gives the real total width.
        unwrapped = cl[0][0]
        for k in range(1, len(cl)):
            unwrapped += _angdiff_deg(cl[k][0], cl[k - 1][0])
        arc_deg = abs(unwrapped - cl[0][0])
        # How well does a straight line fit, and how well does a circle fit?
        line_resid = _line_fit_resid(pts)
        circ = _circle_fit(pts)
        # How wide is the group, in metres, across the robot's view? (distance x angle)
        mean_r = sum(r for _, r, _ in cl) / len(cl)
        arc_len = mean_r * math.radians(arc_deg)
        # A cone is a small slice of the view, about as wide as a real cone.
        is_cone_shaped = (arc_deg <= _MAX_CONE_ARC_DEG
                          and CONE_DIAM_MIN_M <= arc_len <= CONE_DIAM_MAX_M)
        # It is a CONE if it is cone-sized, fits a circle well (2 cm or less), and fits the
        # circle better than a line. It is a WALL if it is flat, or too wide to be a cone.
        if (circ is not None and is_cone_shaped
                and circ[3] <= _CIRCLE_RESID_MAX and circ[3] < line_resid):
            cx, cy, r, _ = circ
            r = max(CONE_DIAM_MIN_M / 2, min(CONE_DIAM_MAX_M / 2, r))
            cones.append(Cone(cx, cy, r))
            for i in idxs:
                labels[i] = "cone"
        elif line_resid <= _LINE_RESID_MAX or arc_deg > _MAX_CONE_ARC_DEG:
            walls.append(WallSeg(pts[0], pts[-1]))
            for i in idxs:
                labels[i] = "wall"
        # Otherwise the group is unclear (half hidden, or at a join), so it stays
        # "unknown" and is not planned around. The close-range safety layer is the backstop.
    return walls, cones, labels


class ConeMap:
    """Collects the cones seen during a run, in the room's own frame. It keeps a rolling
    window of readings, one per control step, each stored as (direction in the room's
    frame, distance in cm).

    The direction is stored in the ROOM frame: the raw direction from the robot plus the
    robot's estimated heading AT THE MOMENT OF THE READING. This matters. The shape test in
    classify_scan assumes one fixed spot, and a raw direction changes with every degree the
    robot turns between readings. Turning even a little during the roughly 25 readings in a
    window is enough to bend a real wall's points out of a straight line. Using the room
    frame removes that. (Movement across the window is still assumed to be small, the same
    assumption localize.TrackingLocalizer makes when it matches walls.)
    Once a cone is confirmed, it is NEVER removed. Seeing it again only improves the estimate
    of its (x, y, radius).

    One noisy detection does NOT turn straight into an obstacle to plan around. The wider
    and noisier a sensor's beam is (the ultrasonic one especially), the more often the edge of a
    wall briefly looks like a cone for one window. If those were let through, the map would
    never forget them, and every false cone would permanently narrow the planner's map. They
    add up over a run. In one measured ultrasonic run, 19 phantom cones built up over about
    28 seconds. They forced longer and longer detours until the time ran out. That was a time
    out caused by trusting noise, not a collision. So a newly detected cone (one that is not
    already known) joins `as_list()`, which is what the planner sees, only after it has been
    detected `confirm_hits` times. Until then it is just a candidate. Cones from the course's
    true map (`seed(..., known=True)`) are trusted from the first call, because they are not
    noise to begin with."""

    _LOCKED_SNAP_M = 1.0   # how close a detection must be to a known cone to count as that cone (a generous limit; see seed())
    # course_generator.py's cone_wall_margin_m (0.3) limits how close a cone's SURFACE can
    # be to a wall, not its centre. So a real cone's centre is always more than 0.3 m from the
    # wall (by at least its own radius, which is at least 0.019 m on a random or unseen course).
    # 0.3 is the highest limit that is always safe. A higher limit could wrongly reject a real
    # small cone near a wall on a random course. That would be a missed obstacle, which is a
    # safety problem, not just clutter. On the fixed course, some false cones up to about 0.45 m from a wall can still
    # get past this limit. That costs a small detour for an obstacle that is not there, which is
    # not a missed obstacle. We accept that trade on purpose.
    _WALL_EXCLUDE_M = 0.3

    def __init__(self, window: int = 25, merge_dist_m: float = 0.22, bounds=None,
                confirm_hits: int = 3) -> None:
        self._buf: deque[tuple[float, float]] = deque(maxlen=window)
        self._merge = merge_dist_m
        self._bounds = bounds       # optional (xmin, xmax, ymin, ymax). A real cone cannot be
                                    # outside the known room, so anything placed out there is
                                    # a wrong guess, not a discovery
        self._confirm = confirm_hits
        self._origin = (0.0, 0.0)   # the room-frame point that the points in the CURRENT window are measured from
        self.cones: list[tuple[float, float, float]] = []   # (x, y, radius), in the room's frame
        self.hits: list[int] = []   # how many detections were merged into each entry. This shows how
                                    # sure we are (the viewer also uses it for its fade-in)
        self._locked: list[bool] = []   # True once an entry's position came from the known
                                        # course map (see seed())

    def feed(self, bearing_deg: float, range_cm: float,
             px: float, py: float, pyaw: float) -> None:
        """px, py and pyaw are the robot's CURRENT best position and heading in the room frame.
        pyaw is added into the stored direction (see the class description). px and py set the
        origin of the window. They are refreshed on every call, so a slow drift in position
        does not build up across the window either."""
        # Store the reading with its direction turned into the room's frame (see above).
        self._buf.append((math.degrees(pyaw) + bearing_deg, range_cm))
        self._origin = (px, py)
        # Wait until the window is at least half full before looking for cones in it.
        if len(self._buf) < max(6, self._buf.maxlen // 2):
            return
        # Sort the window into walls and cones, and add each cone found to the map.
        _walls, cones, _labels = classify_scan(list(self._buf))
        ox, oy = self._origin
        for cn in cones:
            # cn.x and cn.y are already offsets in the room's frame (the stored direction
            # was in the room frame), so they need no more rotating.
            self.seed(ox + cn.x, oy + cn.y, cn.radius)

    def seed(self, x: float, y: float, r: float, known: bool = False) -> None:
        """Adds one detection, at room position (x, y) with radius r, to the map.

        `known=True` means the position comes from the real course layout. It is trusted
        at once, and it LOCKS that entry's position. After that, a later noisy live detection
        only adds to its hit count and never moves it. Averaging an exact position with
        every later noisy circle-fit estimate would slowly spoil it. We measured one cone
        that was re-detected 26 times. With plain averaging it had still drifted about 12 cm
        from its true position. That is enough to turn a path that was planned to be safe
        into a real collision. A brand-new entry that is not yet known is still averaged
        normally as it collects detections. It still needs `confirm_hits` merges before
        `as_list()` (what the planner sees) includes it.

        A partial view of a cone (a shallow angle, or part of it hidden) pushes the circle
        fit's centre and radius outward. We measured errors up to about 0.8 m from the true
        centre, far beyond `_merge`. Left alone, that would create a brand-new false entry right
        next to the real locked cone, instead of just adding a hit to it. In the viewer it
        shows as a solid blob of the largest radius, and it makes the planner detour around a
        second obstacle for no reason. On the fixed course, known cones are never closer than
        about 0.6 m apart. So snapping any detection to its NEAREST locked entry (within a
        generous limit, not `_merge`) is unambiguous. It fixes this error without ever
        mixing up two real cones."""
        # The checks below run in this order:
        #   1. Outside the room, or (if not from the known map) too close to a wall? Ignore it.
        #   2. Close to a known, locked cone? Count it as another sighting of that cone.
        #   3. Close to any other entry? Merge into it (average the position if not locked).
        #   4. Otherwise it is a new entry, which starts as an unconfirmed candidate.
        if self._bounds is not None:
            xmin, xmax, ymin, ymax = self._bounds
            if not (xmin <= x <= xmax and ymin <= y <= ymax):
                return
            # A real cone's centre is always at least cone_wall_margin_m (in
            # course_generator.py) from any wall. A wall corner's return can trick the
            # cone-shape test in classify_scan, but the false "cone" it makes always lands
            # right at the wall, never in a legal cone position. This check always runs
            # BEFORE any merging. So a string of noisy points near a wall cannot nudge an
            # existing unlocked entry into the excluded zone one merge at a time. The
            # point is simply rejected.
            if (not known
                    and (x - xmin < self._WALL_EXCLUDE_M or xmax - x < self._WALL_EXCLUDE_M
                         or y - ymin < self._WALL_EXCLUDE_M or ymax - y < self._WALL_EXCLUDE_M)):
                return
        if self._locked and not known:
            best_i, best_d = None, self._LOCKED_SNAP_M
            for i, (ex, ey, _er) in enumerate(self.cones):
                if not self._locked[i]:
                    continue
                d = math.hypot(ex - x, ey - y)
                if d < best_d:
                    best_i, best_d = i, d
            if best_i is not None:
                self.hits[best_i] += 1
                return
        for i, (ex, ey, er) in enumerate(self.cones):
            if math.hypot(ex - x, ey - y) < self._merge:
                if self._locked[i]:
                    self.hits[i] += 1        # the position stays exact; only the confidence grows
                else:
                    self.cones[i] = (0.5 * (ex + x), 0.5 * (ey + y), 0.5 * (er + r))
                    self.hits[i] += 1
                if known:
                    self.hits[i] = max(self.hits[i], self._confirm)
                    self._locked[i] = True
                return
        self.cones.append((x, y, r))
        self.hits.append(self._confirm if known else 1)
        self._locked.append(known)

    def as_list(self) -> list[tuple[float, float, float]]:
        """What the planner sees: the known cones, plus anything detected often enough
        to trust. A brand-new one-off candidate is held back here. It is still tracked
        inside and can be confirmed on a later call. This stops a single noisy mistake
        from permanently narrowing the map."""
        return [c for c, h in zip(self.cones, self.hits) if h >= self._confirm]

    def as_list_with_hits(self) -> list[tuple[float, float, float, int, bool]]:
        """For each entry, returns (x, y, radius, hits, locked). `locked` is only for the
        viewer. It lets the confidence fade-in tell a known cone that is already trusted
        (it has no confidence left to build, because its hits start at `confirm_hits`)
        from a live candidate that is still building up."""
        return [(x, y, r, h, lk) for (x, y, r), h, lk in zip(self.cones, self.hits, self._locked)]
