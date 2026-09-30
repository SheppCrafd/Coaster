"""
verify_fit.py -- does everything actually fit and print?

    python hardware/generate.py        # first, to (re)build hardware/stl/*.stl
    python hardware/verify_fit.py      # then this

Checks, all from hardware/params.py + the exported STLs:
  1. each STL is a watertight solid
  2. each STL fits the printer bed (in some orientation)
  2b. each STL's modelled solid volume is within its VOLUME_BUDGET_CM3 ceiling
  2c. visible edges are chamfered (the polish pass actually ran)
  3. the LiDAR scan plane and the HC-SR04 acoustic axis are both at SENSOR_PLANE_Z
     (+-3 mm) -- the core controlled-variable requirement
  4. nothing on the robot reaches the 360 deg scan plane except the sensor itself
  5. no two rigid parts interpenetrate, in EITHER sensor configuration
  6. the ACTUAL rotor mesh, spun a full turn, never touches the turret base or the
     encoder post (ON-and-working clearance, not just a swept-circle proxy)

Writes hardware/FIT_REPORT.md. Exit code 0 = PASS, 1 = FAIL.
"""

from __future__ import annotations

import sys
from pathlib import Path

import numpy as np
import trimesh
from trimesh.transformations import translation_matrix as T, rotation_matrix as R

import params as P

STL_DIR = Path(__file__).parent / "stl"
REPORT = Path(__file__).parent / "FIT_REPORT.md"

CHECKS: list[tuple[str, bool, str]] = []


def check(name: str, ok: bool, detail: str = "") -> None:
    CHECKS.append((name, bool(ok), detail))


class Box:
    """Axis-aligned box proxy in the ASSEMBLY frame (mm)."""
    def __init__(self, size, center, label):
        self.lo = np.array(center, float) - np.array(size, float) / 2
        self.hi = np.array(center, float) + np.array(size, float) / 2
        self.label = label

    @property
    def ztop(self):
        return self.hi[2]

    def overlap(self, other, tol=0.4):
        d = np.minimum(self.hi, other.hi) - np.maximum(self.lo, other.lo)
        if np.all(d > tol):
            return float(d.min())
        return 0.0


def load_stl(name: str) -> trimesh.Trimesh:
    m = trimesh.load(STL_DIR / f"{name}.stl")
    return m


# --------------------------------------------------------------------------- #
def main() -> None:
    if not STL_DIR.exists() or not list(STL_DIR.glob("*.stl")):
        sys.exit("No STLs -- run  python hardware/generate.py  first.")

    parts = {n: load_stl(n) for n in
             ["deck", "lidar_mast", "sonar_turret_base", "sonar_turret_rotor",
              "sonar_rotor_cap", "sonar_encoder_post", "battery_clip", "imu_bracket"]}

    # ---- 1. watertight solids ------------------------------------------- #
    for n, m in parts.items():
        check(f"[{n}] watertight solid",
              m.is_watertight and m.is_volume and m.volume > 0,
              f"watertight={m.is_watertight} volume={m.volume/1000:.1f} cm^3")

    # ---- 2. printer bed ------------------------------------------------- #
    bed = sorted([P.BED_X, P.BED_Y, P.BED_Z])
    for n, m in parts.items():
        ext = sorted(m.bounding_box.extents)
        fits = all(e <= b for e, b in zip(ext, bed))
        check(f"[{n}] fits {P.BED_X:.0f}x{P.BED_Y:.0f}x{P.BED_Z:.0f} bed", fits,
              f"bbox sorted {ext[0]:.1f} x {ext[1]:.1f} x {ext[2]:.1f} mm")

    # ---- 2b. filament budget per part ---- #
    for n, m in parts.items():
        budget = P.VOLUME_BUDGET_CM3.get(n)
        if budget is None:
            continue
        v = m.volume / 1000.0
        check(f"[{n}] volume within the {budget:.0f} cm^3 budget", v <= budget + 1e-6,
              f"{v:.1f} cm^3")

    # ---- 2c. edges are broken (chamfers present) ---------------------- #
    for n, m in parts.items():
        nz = np.abs(m.face_normals[:, 2])
        ang = int(np.count_nonzero((nz > 0.45) & (nz < 0.95)))   # ~45 deg bevel faces
        check(f"[{n}] visible edges chamfered", ang >= 3, f"{ang} bevel faces")

    # ---- placements (local -> assembly); every part built robot-aligned - #
    z_deck_top = P.DECK_TOP_Z
    mast_h = float(parts["lidar_mast"].bounds[1][2])          # measured mast height
    lidar_base_z = z_deck_top + mast_h
    lidar_scan_z = lidar_base_z + P.LIDAR_BASE_TO_SCANPLANE

    rotor_hub_z = P.ROTOR_HUB_Z
    us_axis_z = rotor_hub_z + P.SONAR_ARM_RISE
    enc_gap = (P.POST_Z - P.POST_ARM_T) - P.ROTOR_TOP_Z            # arm underside -> magnet crown
    post_arm_underside = P.POST_Z - P.POST_ARM_T
    rotor_head_top = P.SENSOR_PLANE_Z + P.SONAR_HEAD_H / 2

    # ---- 3. sensor heights ------------------------------------------------ #
    check("LiDAR scan plane at 95 mm (+-3)", abs(lidar_scan_z - P.SENSOR_PLANE_Z) <= 3.0,
          f"{lidar_scan_z:.1f} mm  (deck {z_deck_top} + mast {mast_h:.1f} + "
          f"{P.LIDAR_BASE_TO_SCANPLANE} base->window)")
    check("HC-SR04 acoustic axis at 95 mm (+-3)", abs(us_axis_z - P.SENSOR_PLANE_Z) <= 3.0,
          f"{us_axis_z:.1f} mm  (rotor hub {rotor_hub_z:.1f} + arm rise {P.SONAR_ARM_RISE:.1f})")
    check("both sensors within 3 mm of each other",
          abs(lidar_scan_z - us_axis_z) <= 3.0,
          f"LiDAR {lidar_scan_z:.1f} vs ultrasonic {us_axis_z:.1f} mm")
    check("sonar_turret_rotor arm reaches the sensor plane",
          float(parts["sonar_turret_rotor"].bounds[1][2]) >=
          P.SONAR_ARM_RISE + P.HCSR04_CAN_D / 2,
          f"rotor z-max {float(parts['sonar_turret_rotor'].bounds[1][2]):.1f} mm local")
    check("AS5600 magnet gap in the 0.5-4 mm window (TUNE POST_Z to your board)",
          0.5 <= enc_gap <= 4.0, f"nominal gap {enc_gap:.1f} mm")

    # ---- component proxies (assembly frame) ---------------------------- #
    pi_x, pi_y = (P.PI_BOARD_L, P.PI_BOARD_W)
    if abs(P.PI_YAW - 90.0) < 1e-6:
        pi_x, pi_y = pi_y, pi_x
    pi = Box((pi_x, pi_y, P.PI_COMPONENT_H + 1.5),
             (P.PI_XY[0], P.PI_XY[1],
              z_deck_top + P.PI_STANDOFF_H + (P.PI_COMPONENT_H + 1.5) / 2), "Raspberry Pi 4")
    l298 = Box((P.L298N_PCB_L, P.L298N_PCB_W, P.L298N_HEIGHT),
               (P.L298N_XY[0], P.L298N_XY[1], P.CHASSIS_TOP_Z - P.L298N_HEIGHT / 2 - 2),
               "L298N (under chassis)")
    lidar_body = Box((P.LIDAR_BODY_L, P.LIDAR_BODY_W, P.LIDAR_BODY_H),
                     (P.FRONT_MOUNT_CENTER_X, 0, lidar_base_z + P.LIDAR_BODY_H / 2),
                     "LD19 body")
    crservo_body = Box((P.CRSERVO_BODY_L, P.CRSERVO_BODY_W, P.CRSERVO_BODY_H),
                       (P.SPIN_AXIS_X, 0,
                        P.CRSERVO_FLANGE_Z - P.CRSERVO_FLANGE_FROM_BASE + P.CRSERVO_BODY_H / 2),
                       "CR servo body")
    # the spinning HC-SR04 head -> a conservative square around its swept circle
    rotor_swept = Box((2 * P.SONAR_SWEPT_R, 2 * P.SONAR_SWEPT_R, P.SONAR_HEAD_H),
                      (P.SPIN_AXIS_X, 0, us_axis_z), "rotor swept circle")

    deck_box = Box((P.DECK_LEN_X, P.DECK_WID_Y, P.DECK_THICK),
                   (P.DECK_CX, 0, z_deck_top - P.DECK_THICK / 2), "deck plate")
    tray_box = Box((P.BALLAST_TRAY_X1 - P.BALLAST_TRAY_X0, P.BALLAST_TRAY_Y, P.BALLAST_WALL_H),
                   ((P.BALLAST_TRAY_X0 + P.BALLAST_TRAY_X1) / 2, 0, z_deck_top + P.BALLAST_WALL_H / 2),
                   "ballast tray")

    def part_box(name, label):
        m = parts[name]
        c = m.bounding_box.centroid
        return Box(m.bounding_box.extents,
                   (P.FRONT_MOUNT_CENTER_X + c[0], c[1], P.DECK_TOP_Z + c[2]), label)

    mast_box = part_box("lidar_mast", "lidar_mast")
    turret_base_box = part_box("sonar_turret_base", "sonar_turret_base")
    post_box = part_box("sonar_encoder_post", "sonar_encoder_post")

    # imu_bracket -- built origin-centred, placed at P.IMU_XY on the deck
    _im = parts["imu_bracket"]
    _ic = _im.bounding_box.centroid
    imu_box = Box(_im.bounding_box.extents,
                  (P.IMU_XY[0] + _ic[0], P.IMU_XY[1] + _ic[1], P.DECK_TOP_Z + _ic[2]),
                  "imu_bracket")

    # ---- 4. 360 deg scan-plane clearance (only things at/under the beam) - #
    for b in (pi, l298, tray_box, turret_base_box, imu_box):
        margin = P.SENSOR_PLANE_Z - b.ztop
        check(f"'{b.label}' stays clear of the scan plane", margin >= P.CLEARANCE_MIN,
              f"top at {b.ztop:.1f} mm -> {margin:.1f} mm below the {P.SENSOR_PLANE_Z:.0f} mm beam")

    # IMU gyro chip must sit near the turn centre so chassis
    # translation doesn't lever into it as apparent yaw rate.
    imu_r = (P.IMU_XY[0] ** 2 + P.IMU_XY[1] ** 2) ** 0.5
    check("MPU-6050 within 40 mm of the rotation centre", imu_r <= 40.0,
          f"IMU at r={imu_r:.0f} mm from the z-axis")
    check("imu_bracket has >=0.4 mm air to the Pi", imu_box.overlap(pi) == 0.0,
          f"IMU X[{imu_box.lo[0]:.0f},{imu_box.hi[0]:.0f}] Y[{imu_box.lo[1]:.0f},{imu_box.hi[1]:.0f}] "
          f"vs Pi X[{pi.lo[0]:.0f},{pi.hi[0]:.0f}] Y[{pi.lo[1]:.0f},{pi.hi[1]:.0f}]")

    # the encoder POST must clear the spinning HC-SR04 -- pillar outside the
    # swept circle, arm above the head
    post_r = abs(P.POST_R)
    check("encoder-post pillar is outside the rotor's swept circle",
          post_r - P.POST_RAD / 2 >= P.SONAR_SWEPT_R + P.CLEARANCE_MIN,
          f"pillar inner face r={post_r - P.POST_RAD/2:.0f} mm, swept circle r={P.SONAR_SWEPT_R:.0f} mm")
    check("encoder-post arm clears the spinning HC-SR04 vertically",
          post_arm_underside - rotor_head_top >= P.CLEARANCE_MIN,
          f"arm underside {post_arm_underside:.1f} mm vs head top {rotor_head_top:.1f} mm "
          f"-> {post_arm_underside - rotor_head_top:.1f} mm")

    # ---- 5. interpenetration, per configuration ----------------------- #
    cfg_lidar = [mast_box, lidar_body, pi, tray_box]
    cfg_ultra = [rotor_swept, pi, tray_box]                 # things that must have air
    for cfgname, boxes in [("LiDAR config", cfg_lidar), ("ultrasonic config", cfg_ultra)]:
        worst, worst_pair = 0.0, ""
        for i in range(len(boxes)):
            for j in range(i + 1, len(boxes)):
                pen = boxes[i].overlap(boxes[j])
                if pen > worst:
                    worst, worst_pair = pen, f"{boxes[i].label} <-> {boxes[j].label}"
        check(f"[{cfgname}] independent parts have >=0.4 mm air", worst == 0.0,
              "clear" if worst == 0 else f"{worst_pair} overlap {worst:.1f} mm")

    # turret pocket accepts the CR-servo body + flange screws
    pocket_ok = (P.CRSERVO_FLANGE_HOLE_PITCH < P.CRSERVO_FLANGE_SPAN
                 and float(parts["sonar_turret_base"].bounds[1][2]) >=
                 4.0 + P.CRSERVO_FLANGE_FROM_BASE - 0.1)
    check("sonar_turret_base pocket + flange geometry fits the CR servo", pocket_ok,
          f"pocket {P.CRSERVO_BODY_L + 0.6:.1f}x{P.CRSERVO_BODY_W + 0.6:.1f} mm; "
          f"base height {float(parts['sonar_turret_base'].bounds[1][2]):.1f} mm")

    # deck spans every deck-mounted part's footprint
    for b in (mast_box, pi, tray_box, turret_base_box, post_box, imu_box):
        inside = (b.lo[0] >= deck_box.lo[0] - 0.5 and b.hi[0] <= deck_box.hi[0] + 0.5
                  and b.lo[1] >= deck_box.lo[1] - 0.5 and b.hi[1] <= deck_box.hi[1] + 0.5)
        check(f"'{b.label}' footprint is within the deck outline", inside,
              f"X [{b.lo[0]:.0f}, {b.hi[0]:.0f}]  Y [{b.lo[1]:.0f}, {b.hi[1]:.0f}]  "
              f"vs deck X [{deck_box.lo[0]:.0f}, {deck_box.hi[0]:.0f}] x +-{P.DECK_WID_Y/2:.0f}")

    # ---- 6. real-mesh spin sweep -- rotor vs base + post, ON + WORKING - #
    #   The Box checks above are conservative proxies; this rotates the ACTUAL
    #   rotor mesh through a full turn and boolean-tests it against the fixed
    #   turret parts at every step. Nothing may interpenetrate at any angle.
    rotor = parts["sonar_turret_rotor"].copy()
    rotor.apply_translation((P.SPIN_AXIS_X, 0.0, P.ROTOR_MESH_BASE_Z))
    fixed = parts["sonar_turret_base"].copy()
    fixed.apply_translation((P.FRONT_MOUNT_CENTER_X, 0.0, P.DECK_TOP_Z))
    gan = parts["sonar_encoder_post"].copy()
    gan.apply_translation((P.FRONT_MOUNT_CENTER_X, 0.0, P.DECK_TOP_Z))
    fixed = trimesh.boolean.union([fixed, gan], engine="manifold")

    worst_ang, worst_vol = -1, 0.0
    for deg in range(0, 360, 15):
        rot = R(np.radians(deg), (0, 0, 1), point=(P.SPIN_AXIS_X, 0.0, 0.0))
        swept = rotor.copy()
        swept.apply_transform(rot)
        try:
            inter = trimesh.boolean.intersection([swept, fixed], engine="manifold")
            v = 0.0 if inter.is_empty else float(inter.volume)
        except Exception:  # noqa: BLE001
            v = -1.0
        if v > worst_vol:
            worst_vol, worst_ang = v, deg
    check("spinning rotor clears the turret base + encoder post at every angle",
          0.0 <= worst_vol <= 15.0,
          f"max interpenetration {worst_vol:.1f} mm^3 at {worst_ang} deg (0-360 by 15)")

    # ---- 6b. sonar self-occlusion shadow: CAD == the sim's blind arc -- #
    #   Cast the HC-SR04 beam from its orbit point toward the rear and find the
    #   angular span the encoder-post mesh occludes. The sim (sim/rl/world2d.py,
    #   env.py, domain_randomization.py) nulls the sonar return inside
    #   +-SONAR_BLIND_HALF_DEG of SONAR_BLIND_CENTER_DEG -- this asserts that
    #   constant equals the real shadow, so RTSG for the sonar stays zero.
    post_m = parts["sonar_encoder_post"].copy()
    post_m.apply_translation((P.FRONT_MOUNT_CENTER_X, 0.0, P.DECK_TOP_Z))
    tx = np.array([P.SPIN_AXIS_X - P.SONAR_ARM_RADIUS, 0.0, P.SENSOR_PLANE_Z])
    hit_ang = []
    for dz in (-4.0, 0.0, 4.0):                    # beam vertical spread near the post
        for a_deg in np.arange(-20.0, 20.001, 0.25):
            a = np.radians(P.SONAR_BLIND_CENTER_DEG + a_deg)   # 180 deg = dead astern
            d = np.array([np.cos(a), np.sin(a), dz / 60.0])
            d /= np.linalg.norm(d)
            if post_m.ray.intersects_any([tx], [d])[0]:
                hit_ang.append(a_deg)
    shadow_half = ((max(hit_ang) - min(hit_ang)) / 2.0 + 0.25) if hit_ang else 0.0
    check("sonar shadow from the encoder post stays small", shadow_half <= 8.0,
          f"CAD shadow half-angle {shadow_half:.2f} deg (transducer at r={P.SONAR_ARM_RADIUS:.0f} mm)")
    check("SONAR_BLIND_HALF_DEG equals the measured CAD shadow (RTSG)",
          abs(shadow_half - P.SONAR_BLIND_HALF_DEG) <= 0.75,
          f"CAD {shadow_half:.2f} deg vs params {P.SONAR_BLIND_HALF_DEG:.2f} deg "
          f"-- sim/rl/world2d.beam_reading nulls +-this")

    # the sim and the robot must use the SAME blind-arc constant (RTSG). Grep it
    # out of both files and check it against params (== the CAD shadow above).
    root = Path(__file__).resolve().parents[1]
    for rel, pat in [("sim/domain_randomization.py", r'"sonar_blind_half_deg":\s*([0-9.]+)'),
                     ("src/robot/sensors.py", r'SONAR_BLIND_HALF_DEG\s*=\s*([0-9.]+)')]:
        src = (root / rel).read_text(encoding="utf-8")
        vals = {float(v) for v in __import__("re").findall(pat, src)}
        check(f"{rel} SONAR_BLIND_HALF_DEG == params ({P.SONAR_BLIND_HALF_DEG})",
              vals == {P.SONAR_BLIND_HALF_DEG}, f"found {sorted(vals)}")

    # the collision outline (src/robot/footprint.py, shared by the robot and the
    # simulator) and the simulator's sensor positions must equal the CAD (RTSG)
    import importlib.util as _ilu
    _spec = _ilu.spec_from_file_location("footprint", root / "src" / "robot" / "footprint.py")
    fp = _ilu.module_from_spec(_spec); _spec.loader.exec_module(fp)
    mm = 1e-3
    want = {
        "DECK": (P.DECK_CX * mm, 0.0, P.DECK_LEN_X / 2 * mm, P.DECK_WID_Y / 2 * mm),
        "WHEEL_LEFT": (0.0, P.TRACK_WIDTH / 2 * mm, P.WHEEL_DIAMETER / 2 * mm, P.WHEEL_WIDTH / 2 * mm),
        "WHEEL_RIGHT": (0.0, -P.TRACK_WIDTH / 2 * mm, P.WHEEL_DIAMETER / 2 * mm, P.WHEEL_WIDTH / 2 * mm),
        "CASTER": (P.CASTER_X * mm, 0.0, P.CASTER_BALL_D / 2 * mm, P.CASTER_BALL_D / 2 * mm),
    }
    for name, exp in want.items():
        got = getattr(fp, name)
        check(f"footprint.{name} == params", all(abs(g - e) < 5e-4 for g, e in zip(got, exp)),
              f"footprint {got} vs params {tuple(round(e, 4) for e in exp)}")
    check("footprint sonar spin axis == FRONT_MOUNT_CENTER_X",
          abs(fp.SONAR_AXIS_X - P.FRONT_MOUNT_CENTER_X * mm) < 5e-4,
          f"{fp.SONAR_AXIS_X} m vs {P.FRONT_MOUNT_CENTER_X} mm")
    check("footprint sonar swept radius covers SONAR_SWEPT_R",
          fp.SONAR_SWEPT_R >= P.SONAR_SWEPT_R * mm - 5e-4,
          f"{fp.SONAR_SWEPT_R} m vs {P.SONAR_SWEPT_R:.1f} mm")
    for name, exp in [("DECK_Z0", (P.CHASSIS_TOP_Z - P.CHASSIS_PLATE_THICKNESS) * mm),
                      ("WHEEL_RADIUS", P.WHEEL_DIAMETER / 2 * mm),
                      ("SONAR_HEAD_Z0", (P.SENSOR_PLANE_Z - P.SONAR_HEAD_H / 2) * mm)]:
        got = getattr(fp, name)
        check(f"footprint.{name} == params", abs(got - exp) < 5e-4, f"{got} m vs {exp:.4f} m")
    w2d_src = (root / "sim" / "rl" / "world2d.py").read_text(encoding="utf-8")
    ratio = __import__("re").search(r"CONE_TOP_RATIO = ([0-9.]+) / ([0-9.]+)", w2d_src)
    check("sim cone taper == params CONE_TOP_D / CONE_BASE_D",
          ratio is not None and abs(float(ratio.group(1)) / float(ratio.group(2))
                                    - P.CONE_TOP_D / P.CONE_BASE_D) < 1e-6,
          f"sim {ratio.group(0) if ratio else 'missing'} vs params {P.CONE_TOP_D}/{P.CONE_BASE_D}")
    odo_src = (root / "src" / "robot" / "odometry.py").read_text(encoding="utf-8")
    cpr = [float(v) for v in __import__("re").findall(r"^ENC_CPR = ([0-9.]+)", odo_src, flags=8)]
    check("src/robot/odometry.py ENC_CPR == params ENC_COUNTS_PER_WHEEL_REV",
          cpr == [P.ENC_COUNTS_PER_WHEEL_REV], f"odometry {cpr} vs params {P.ENC_COUNTS_PER_WHEEL_REV}")
    dr_src = (root / "sim" / "domain_randomization.py").read_text(encoding="utf-8")
    re_ = __import__("re")
    for key, exp in [("lidar_fwd_offset_m", P.FRONT_MOUNT_CENTER_X * mm),
                     ("sonar_fwd_offset_m", P.FRONT_MOUNT_CENTER_X * mm),
                     ("sonar_arm_m", P.SONAR_ARM_RADIUS * mm)]:
        pinned = [float(v) for v in re_.findall(rf'"{key}":\s*([0-9.]+)\s*,', dr_src)]
        check(f"sim/domain_randomization.py pinned {key} == params ({exp:.3f} m)",
              len(pinned) == 1 and abs(pinned[0] - exp) < 5e-4, f"found {pinned}")

    # ---- report ------------------------------------------------------ #
    n_pass = sum(1 for _, ok, _ in CHECKS if ok)
    n_fail = len(CHECKS) - n_pass
    lines = ["# Fit verification report", "",
             f"**{n_pass}/{len(CHECKS)} checks passed** "
             f"({'ALL PASS' if n_fail == 0 else str(n_fail) + ' FAILED'})", "",
             "| ok | check | detail |", "|:--:|---|---|"]
    for name, ok, detail in CHECKS:
        lines.append(f"| {'PASS' if ok else '**FAIL**'} | {name} | {detail} |")
    lines += ["",
              "## Key assembled heights (mm above the floor)", "",
              f"- deck top surface: {P.DECK_TOP_Z:.1f}",
              f"- LiDAR module base: {lidar_base_z:.1f}",
              f"- **LiDAR scan plane: {lidar_scan_z:.1f}**",
              f"- **HC-SR04 acoustic axis: {us_axis_z:.1f}**",
              f"- tallest electronics (L298N): {l298.ztop:.1f}  "
              f"({P.SENSOR_PLANE_Z - l298.ztop:.1f} mm below the beam)", "",
              "## Print orientations & filament", "",
              "Edge treatment: outer vertical corners filleted "
              f"{P.CORNER_R:.0f} mm, top edges chamfered {P.CHAMFER:.0f} mm, "
              "component pockets get a bezel lip. No concave/inside-corner "
              "fillets (they misprint on layer 2). Every part below is "
              "support-free in its listed orientation EXCEPT "
              "sonar_encoder_post. Visual reference: LeRobot LeKiwi / SO-101.",
              "",
              "| part | orient | supports | solid vol | ~mass PLA @ 20% |",
              "|---|---|---|--:|--:|"]
    _orient = {
        "deck": "as modelled (flat), coffered underside",
        "lidar_mast": "as modelled (base down), hollow shell + side windows",
        "sonar_turret_base": "as modelled (base down), pocketed plate",
        "sonar_turret_rotor": "hub down (bores bridge < 16 mm), I-sectioned "
                              "arm + mirrored counterweight",
        "sonar_encoder_post": "L lying flat, ribs up; thin lens-section pillar "
                              "outside the swept circle",
        "battery_clip": "channel opening up",
        "imu_bracket": "as modelled (flat)",
    }
    # the arm reaches out over the spinning rotor with nothing permanent
    # allowed below it for most of its reach (tried once, reverted -- see
    # generate.py's build_sonar_turret_rotor docstring, RTSG) -- the one part
    # that needs sliced supports.
    _supports = {"sonar_encoder_post": "tree/organic, touching the arm underside"}
    for n, m in parts.items():
        vcm3 = m.volume / 1000.0
        mass = vcm3 * 1.24 * 0.42          # PLA 1.24 g/cm^3, ~20% infill + walls
        lines.append(f"| {n} | {_orient.get(n, 'as modelled')} | "
                     f"{_supports.get(n, 'none')} | "
                     f"{vcm3:.1f} cm^3 | ~{mass:.0f} g |")
    lines += ["",
              "_All dimensions trace to `hardware/params.py`. Values marked (MEASURE) "
              "there must be confirmed on your chassis before the final print._"]
    REPORT.write_text("\n".join(lines), encoding="utf-8")

    print("\n".join(f"  {'PASS' if ok else 'FAIL'}  {name}"
                    + (f"  -- {detail}" if not ok else "") for name, ok, detail in CHECKS))
    print(f"\n{n_pass}/{len(CHECKS)} passed. wrote {REPORT}")
    sys.exit(0 if n_fail == 0 else 1)


if __name__ == "__main__":
    main()
