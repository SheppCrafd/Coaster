"""
perception.py  --  classical wall-vs-cone classifier from a raw spinning-beam scan.

Input: a list of (bearing_deg, range_cm) samples taken from ONE static vantage
point -- no translation between samples. True during the startup still-spin
(SpinLocalizer's acquisition) and for the short rolling windows the continuous
tracker re-classifies during the drive (translation over that window is small
enough that treating it as a fixed vantage point doesn't bias the shape test).

Classifies each contiguous angular run of returns as:
  WALL -- long, angularly wide, flat (low residual to a straight-line fit).
  CONE -- a short arc whose width is consistent with the known PHYSICAL cone
          diameter (a build constant, not a position) and that bulges closer
          than a line fit would predict (fits a circle better than a line).
  (dropped) -- neither: an occluded/partial cluster, a scan seam. The planner
          only plans against confidently-classified obstacles; the navigator's
          beam-reactive layer (navigator.py _REACT_*) is the safety net for
          whatever this drops.

Deterministic geometry only -- no ground truth, no privileged position data.
Identical on sim and hardware (same (bearing_deg, range_cm) shape either way).
"""
from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass

# Physical cone size is a KNOWN BUILD CONSTANT (the cones are ~4in/0.1016m
# diameter, course.CONE_RADIUS_M*2) -- this is not the same as knowing WHERE
# the cones are. Padded generously for the sim's domain-randomised cone-size
# range (course_generator.CONE_SIZE_RANGE_M: 0.019-0.152 m radius) and for
# arc-length estimation error.
CONE_DIAM_MIN_M = 0.03
CONE_DIAM_MAX_M = 0.34

_NO_ECHO_CM = 1199.5       # obs_spec.BEAM_MAX_M(12.0m)*100 - 0.5 -- a "nothing there" reading,
                          # NOT a real surface. Left in the cluster stream it either fits
                          # neither shape (constant range vs bearing is a circle-about-the-
                          # sensor, not a wall line) or, worse, silently FRAGMENTS a real wall
                          # run that a brief dropout interrupts mid-sweep -- filter it before
                          # it ever reaches the clusterer.

_BEARING_GAP_DEG = 8.0     # break a cluster on a bearing gap this big (dropout)
_RANGE_JUMP_M = 0.25       # break a cluster on a range jump this big
_MIN_CLUSTER_PTS = 3
_LINE_RESID_MAX = 0.02     # m RMS -- below this, a cluster reads wall-flat
_CIRCLE_RESID_MAX = 0.02   # m RMS -- below this, a cluster fits a circle
_MAX_CONE_ARC_DEG = 55.0   # a cone is always a small angular slice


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
    """Total-least-squares line fit -> RMS perpendicular residual."""
    n = len(pts)
    mx = sum(p[0] for p in pts) / n
    my = sum(p[1] for p in pts) / n
    sxx = sum((p[0] - mx) ** 2 for p in pts)
    syy = sum((p[1] - my) ** 2 for p in pts)
    sxy = sum((p[0] - mx) * (p[1] - my) for p in pts)
    theta = 0.5 * math.atan2(2.0 * sxy, sxx - syy)
    nx, ny = -math.sin(theta), math.cos(theta)
    resid2 = sum(((p[0] - mx) * nx + (p[1] - my) * ny) ** 2 for p in pts)
    return math.sqrt(resid2 / n)


def _circle_fit(pts):
    """Kasa algebraic circle fit -> (cx, cy, r, rms_residual) or None."""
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
    r = math.sqrt(sum((p[0] - cx) ** 2 + (p[1] - cy) ** 2 for p in pts) / n)
    resid2 = sum((math.hypot(p[0] - cx, p[1] - cy) - r) ** 2 for p in pts)
    return cx, cy, r, math.sqrt(resid2 / n)


def cluster(samples):
    """samples: [(bearing_deg, range_cm), ...], any order ->
    list of clusters, each a list of (bearing_deg_wrapped, range_m, orig_idx).

    Sorting by raw `bearing % 360` alone is NOT a physically correct angular
    walk order for a cluster that happens to straddle 0/360 (e.g. bearings
    358, 359, 0, 1, 2 sort as [0, 1, 2, 358, 359] -- numerically far apart,
    physically one contiguous arc). Fix: find the single LARGEST gap in the
    full circular scan (guaranteed, generically, to fall in genuinely empty
    space -- a real obstacle cluster is exactly where the scan is dense, not
    where the biggest gap is) and cut the circle there instead of at the
    arbitrary 0 deg mark. Every remaining consecutive pair in the resulting
    linear order is then a true physical neighbour, so a plain forward scan
    for gaps > _BEARING_GAP_DEG correctly finds every real cluster boundary
    without a separate wrap special-case."""
    valid = [i for i in range(len(samples)) if samples[i][1] < _NO_ECHO_CM]
    order = sorted(valid, key=lambda i: samples[i][0] % 360.0)
    pts = [(samples[i][0] % 360.0, samples[i][1] / 100.0, i) for i in order]
    n = len(pts)
    if n == 0:
        return []
    if n == 1:
        return [pts]
    gaps = [pts[i + 1][0] - pts[i][0] for i in range(n - 1)]
    gaps.append(360.0 - pts[-1][0] + pts[0][0])          # wraparound gap, index n-1
    cut = max(range(n), key=lambda i: gaps[i])            # biggest gap ends right after `cut`
    rot = pts[cut + 1:] + pts[:cut + 1]

    clusters, cur = [], [rot[0]]
    prev_mod = rot[0][0]
    for i in range(1, len(rot)):
        b, r, idx = rot[i]
        d = b - prev_mod
        if d < 0.0:
            d += 360.0                                    # only true right at the seam (index 0 of rot)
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
    """-> (walls: list[WallSeg], cones: list[Cone], labels: list[str]).

    walls/cones geometry is in the scan's own EGO frame. `labels` is aligned to
    the INPUT `samples` order (one of "wall" / "cone" / "unknown" per sample) --
    what callers use to filter a raw beam stream down to wall-only returns for
    localization scan-matching."""
    labels = ["unknown"] * len(samples)
    walls, cones = [], []
    for cl in cluster(samples):
        if len(cl) < _MIN_CLUSTER_PTS:
            continue
        pts = [_to_xy(b, r) for b, r, _ in cl]
        idxs = [i for _, _, i in cl]
        # unwrap the bearing sequence before measuring its span -- consecutive
        # points in `cl` are guaranteed close in ANGLE (that's how cluster()
        # grouped them), but a cluster straddling the 0/360 seam has a first
        # and last bearing that are numerically far apart (e.g. 0.2, 359.8)
        # despite the true arc being a few degrees wide; walking the small
        # consecutive deltas gives the real total sweep.
        unwrapped = cl[0][0]
        for k in range(1, len(cl)):
            unwrapped += _angdiff_deg(cl[k][0], cl[k - 1][0])
        arc_deg = abs(unwrapped - cl[0][0])
        line_resid = _line_fit_resid(pts)
        circ = _circle_fit(pts)
        mean_r = sum(r for _, r, _ in cl) / len(cl)
        arc_len = mean_r * math.radians(arc_deg)
        is_cone_shaped = (arc_deg <= _MAX_CONE_ARC_DEG
                          and CONE_DIAM_MIN_M <= arc_len <= CONE_DIAM_MAX_M)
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
        # else: ambiguous cluster (partial occlusion, a seam) -- left "unknown",
        # not planned against. The beam-reactive layer is the backstop.
    return walls, cones, labels


class ConeMap:
    """Accumulates ROOM-frame cone detections over a run from a rolling window
    of (room-frame bearing, range_cm) samples, one per control step. Buffering
    the ROOM-frame bearing (raw body bearing + the chassis heading estimate AT
    CAPTURE TIME), not the raw body bearing, matters: classify_scan's shape
    test assumes one static vantage point, and a raw body bearing drifts with
    every degree the chassis turns between samples -- turning through even a
    modest arc during the ~25-sample window is enough to shear a real wall's
    points out of a line. Room-frame bearing removes that (translation across
    the window is still assumed small, same as localize.TrackingLocalizer's
    wall-matching). A cone once confirmed is NEVER removed; a re-observation
    only refines its (x, y, radius) estimate.

    A single noisy detection does NOT immediately become a planning obstacle:
    the wider/noisier a sensor's beam (sonar especially), the more often a
    wall edge briefly looks cone-shaped for one window. Left unfiltered,
    ConeMap never forgets, so each false positive permanently narrows the
    planner's map, and they compound over a run (measured: one real sonar
    episode accumulated 19 phantom cones over ~28 s, forcing longer and
    longer detours until the clock ran out -- a timeout caused by trusting
    noise, not a collision). A newly detected (not already-known) cone only
    enters `as_list()` -- what the planner actually sees -- once it's been
    re-detected `confirm_hits` times; until then it's an unconfirmed
    candidate. Known cones (`seed(..., known=True)`, the course's actual
    map) are trusted from the first call -- they're not noise to begin with."""

    _LOCKED_SNAP_M = 1.0   # generous nearest-locked-cone snap cap -- see seed()
    # course_generator.py's cone_wall_margin_m (0.3) bounds the cone's
    # SURFACE, not its centre, so a real centre is technically always
    # > 0.3 m out (by its own radius, minimum 0.019 m on a random/heldout
    # course). 0.3 is the universal safe ceiling -- anything higher risks
    # rejecting a genuine small-radius cone near a wall on a random course,
    # which is a missed obstacle (a safety issue), not just clutter. Some
    # wall-corner misfires up to ~0.45 m out can still slip past this on the
    # hero course specifically; that's an extra phantom obstacle costing a
    # small detour, not a missed one -- an acceptable, deliberate trade.
    _WALL_EXCLUDE_M = 0.3

    def __init__(self, window: int = 25, merge_dist_m: float = 0.22, bounds=None,
                confirm_hits: int = 3) -> None:
        self._buf: deque[tuple[float, float]] = deque(maxlen=window)
        self._merge = merge_dist_m
        self._bounds = bounds       # optional (xmin, xmax, ymin, ymax) -- a real cone
                                    # can't be outside the known room rectangle, so anything
                                    # projected out there is a misclassification, not a find
        self._confirm = confirm_hits
        self._origin = (0.0, 0.0)   # room-frame origin the CURRENT window's points are relative to
        self.cones: list[tuple[float, float, float]] = []   # (x, y, radius), room frame
        self.hits: list[int] = []   # detections merged into each entry -- a confidence
                                    # signal (also what the viewer's opacity ramp reads)
        self._locked: list[bool] = []   # True once an entry's position came from the known
                                        # course map -- see seed()

    def feed(self, bearing_deg: float, range_cm: float,
             px: float, py: float, pyaw: float) -> None:
        """px, py, pyaw: the CURRENT best room-frame pose estimate. pyaw folds
        into the buffered bearing (see class docstring); px, py anchor the
        window's origin -- refreshed each call so a slow drift in position
        doesn't accumulate across the window either."""
        self._buf.append((math.degrees(pyaw) + bearing_deg, range_cm))
        self._origin = (px, py)
        if len(self._buf) < max(6, self._buf.maxlen // 2):
            return
        _walls, cones, _labels = classify_scan(list(self._buf))
        ox, oy = self._origin
        for cn in cones:
            # cn.x/cn.y are already room-frame-aligned offsets (the buffered
            # bearing was room-frame) -- no further rotation needed.
            self.seed(ox + cn.x, oy + cn.y, cn.radius)

    def seed(self, x: float, y: float, r: float, known: bool = False) -> None:
        """Merge one room-frame (x, y, radius) detection into the map.
        `known=True` (the actual course layout) is trusted immediately AND
        LOCKS that entry's position: once an entry's (x, y) came from the
        true course map, a later noisy live re-detection only adds to its
        hit count, never drifts its position. Averaging a known-exact
        position against every subsequent noisy circle-fit estimate would
        otherwise corrupt it over time -- measured: a cone confirmed by 26
        re-detections had still drifted ~12 cm from its true position under
        naive averaging, enough to turn a planned-safe pass into a real
        collision. A brand-new (not-yet-known) entry still averages normally
        as it accumulates detections, and still needs `confirm_hits` merges
        before `as_list()` (the planner's view) includes it.

        A partial-arc view of a cone (grazing angle, near occlusion) biases
        the Kasa circle fit's center and radius outward -- measured: up to
        ~0.8 m off the true center, well past `_merge`. Left as-is, that
        spawns a brand-new phantom entry sitting right next to the real,
        already-locked cone instead of just adding a hit to it: rendered as
        a solid, maxed-out-radius blob in the viewer, and a second obstacle
        the planner has to detour around for nothing. Known/locked cones are
        never closer than ~0.6 m apart on the hero course, so snapping any
        detection to its NEAREST locked entry (within a generous cap, not
        `_merge`) is unambiguous and catches this bias without ever risking
        two real cones being confused for each other."""
        if self._bounds is not None:
            xmin, xmax, ymin, ymax = self._bounds
            if not (xmin <= x <= xmax and ymin <= y <= ymax):
                return
            # a real cone's centre is always >= cone_wall_margin_m
            # (course_generator.py) from any wall -- a wall corner's return
            # can misfire classify_scan's cone-shape test, but the resulting
            # "cone" always lands right at the wall, not a legal cone
            # position. Checked unconditionally, BEFORE any merge, so a
            # string of near-wall noisy points can't walk an existing
            # unlocked entry's averaged position into the exclusion zone one
            # merge at a time either -- this rejects the point outright.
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
                    self.hits[i] += 1        # position stays exact; only confidence grows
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
        """The planner's view: known cones + anything re-detected enough
        times to trust. A brand-new one-off candidate is withheld here (it's
        still tracked internally and can still be confirmed next call) so a
        single noisy misclassification can't permanently narrow the map."""
        return [c for c, h in zip(self.cones, self.hits) if h >= self._confirm]

    def as_list_with_hits(self) -> list[tuple[float, float, float, int, bool]]:
        """(x, y, r, hits, locked) per entry -- `locked` (viewer only) lets
        the confidence-ramp render distinguish an already-trusted known cone
        (no meaningful "confidence" left to build; hits already starts at
        `confirm_hits`) from a genuine live candidate still ramping up."""
        return [(x, y, r, h, lk) for (x, y, r), h, lk in zip(self.cones, self.hits, self._locked)]
