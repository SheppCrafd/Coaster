# hardware/ — printed parts

Eight printable parts mount the sensors and electronics on a generic 2WD + front-caster
chassis (`imu_bracket` was added with the MPU-6050 IMU + wheel encoders —
`docs/iteration-history.md`, Change 35; `sonar_rotor_cap` was added later, splitting
the sonar rotor's sensor head into two pieces so the HC-SR04 module can actually be
assembled into it). Everything is generated from one
parameter file, and a script checks the fit, filament budget, and the spinning-rotor clearance.

```
params.py        every dimension, one place. Values marked (MEASURE) depend on
                 YOUR chassis kit -- confirm them before the final print.
generate.py      python hardware/generate.py   ->  hardware/stl/*.stl
verify_fit.py    python hardware/verify_fit.py ->  hardware/FIT_REPORT.md
stl/             the parts (regenerated, not hand-edited)
FIT_REPORT.md    latest verification result
```

## Workflow

```bash
pip install trimesh manifold3d numpy-stl
python hardware/generate.py
python hardware/verify_fit.py        # every check must PASS
```

Then, once you have the physical chassis:

1. Measure `CHASSIS_TOP_Z` (floor to the top of the chassis plate),
   `WHEEL_DIAMETER`, `TRACK_WIDTH` (driven wheels), `CASTER_X` (axle → caster).
   Put them in `params.py`.
2. When the LiDAR arrives, measure the height of its optical window centre above
   the module base and set `LIDAR_BASE_TO_SCANPLANE` (datasheet says ~24 mm).
3. Re-run both scripts. If `verify_fit.py` still passes, print.

## The parts

| Part | What it does | Print notes |
|---|---|---|
| `deck` | Main plate. Bolts to the chassis via 4 obround slots (fits any hole pattern) + VHB tape. Carries the Pi (printed standoffs), the shared front sensor mount (a **dovetail rail** + 1 retention screw — see below), and a rear tray you fill with coins/washers to match the two build masses. | Flat, no supports. |
| `lidar_mast` | Raises the LD19 so its scan plane sits at **95 mm**. 3× M2.5 to the LD19 base (46.8 × 31.92 mm pattern, from the datasheet), rear cable slot. Bolts to the front mount. | Base down, no supports. |
| `sonar_turret_base` | Cradles the **continuous-rotation servo** (shaft up) on the front mount; a lid plate takes the **slip-ring** stator; two rear bosses take the encoder post. Cable notch at the rear. | Base down, no supports. |
| `sonar_turret_rotor` | Spins on the servo. A radial arm carries the HC-SR04 with its acoustic axis at **95 mm**; a magnet pocket in the crown faces the encoder. Rides in the slip-ring rotor so wires don't wind up. A **solid mirrored counterweight** on the opposite side balances the arm (it used to be a single-sided arm — a real spinning imbalance), and a **thrust-bearing ring** on the underside rides on the turret base's lid so the rotor's weight sits on a real bearing surface instead of hanging off the servo horn alone. Roughly doubled the part's mass (see `FIT_REPORT.md`) — the counterweight is deliberately generous since the real HC-SR04 module's weight isn't known precisely from here; if the CR servo struggles to spin it up to `SONAR_SPIN_HZ`, hollow the counterweight out some. The sensor head is **open on top**, not sealed — see `sonar_rotor_cap` below; it's the other half. | Hub down; 16 mm bores bridge fine. |
| `sonar_rotor_cap` | The sensor head's other half. `sonar_turret_rotor` only builds the head up to the transducer bore's own centreline so the HC-SR04 module (and its wires, routed toward the hub) can actually be dropped in from above during assembly — this small cap closes it afterward, glued or screwed onto 2 alignment pegs on the cradle. Splitting the head at the bore's own centreline means each half only needs a half-cylinder cut, and together they re-form the full round hole. | As modelled, no supports. |
| `sonar_encoder_post` | A **thin lens-section pillar** (wide radially = stiff, ~4 mm tangentially = small shadow) rearward of the swept circle, with a short top arm reaching in over the spin axis to hold the **AS5600** face-down ~1.5 mm above the rotor magnet. Bolts to the base's two rear bosses. Its acoustic shadow is a **~7.5° rear dead-zone** — modelled 1:1 in the sim (`SONAR_BLIND_HALF_DEG`, see below) so RTSG stays zero. | Base down. **This is the one part that needs sliced supports** (tree/organic, touching only the arm's underside) — the arm has to reach out over the spinning rotor with nothing permanent below it for most of its length; a support rib was tried and rejected because it widened the real acoustic shadow past what the trained policies assume (see `generate.py`). |
| `battery_clip` | Under-chassis cradle: the 18650×2 holder drops in and two zip ties lash it to the chassis lower plate (heavy items low, short motor wires). | Channel opening up, no supports. |
| `imu_bracket` | **(Change 35, rebuilt from scratch after 4 patches on an earlier post-and-ledge design kept failing)** A simple open-frame plate for the **MPU-6050/GY-521** breakout, near the wheel-axle plane within 40 mm of the turn centre. A registration rim sized to the real board (plus a snug clearance) holds it flat, chip up; one rim wall is left fully open for the header + wire bundle. 2× M2.5 self-tappers hold the board straight through the solid base plate at the real datasheet hole position (guaranteed to land in material — the base is solid under the whole board footprint, not a rail that has to line up with it); 2× M3 through two small end tabs bolt the whole thing to the deck. | Flat, no supports. |
| `wall_corner_bracket` | **Arena accessory, not a robot part** — not swept/collision-checked. Tapes to the floor, grips a rolled-paper arena wall through a 90° corner turn between **two separate nested L-shaped walls** (an outer wall and an inner wall, each independently a full connected L, with a paper-width gap open between them the whole way round). Curved (quarter-circle) fillets throughout, including a rounded exterior corner edge. Print 4 (one per course corner) — see `docs/bill-of-materials.md` "Arena — walls". | Corner down, no supports. |

## Sensor self-occlusion (RTSG)

Each spinning sensor sees a little of its own structure once per revolution:

- **sonar** — the `sonar_encoder_post`. `verify_fit.py` casts the HC-SR04 beam
  from its orbit point at the real post mesh and measures the shadow
  (**~3.75° half-angle**, dead astern); it asserts `params.SONAR_BLIND_HALF_DEG`
  equals that, and that `sim/domain_randomization.py` and `src/robot/sensors.py`
  carry the same number.
- **lidar** — the LD19's own ribbon-exit sector (`LIDAR_BLIND_HALF_DEG`, ~0–3°,
  DR-ranged).

The sim (`sim/rl/world2d.py::beam_reading`, via `env.py`) and the robot
(`src/robot/sensors.py`) null the return inside `±HALF` of `180°` (body frame)
by the identical rule — so the real-to-sim gap for the occlusion is **zero by
construction**, not by hoping the beam misses.

## Design language

Reference: **LeRobot LeKiwi / SO-101**. Outer convex vertical edges are
filleted (`CORNER_R`), top edges chamfered (`CHAMFER`), seated components get a
bezel lip (`BEZEL_DEPTH`) — all set in `params.py`. No concave / inside-corner
fillets: they misprint on the second layer. Bodies are shelled or coffered to a
per-part `VOLUME_BUDGET_CM3` ceiling that `verify_fit.py` enforces. Every part except `sonar_encoder_post` prints support-free in the
orientation `FIT_REPORT.md` lists (an automated overhang check --
`hardware/_overhang_check.py` -- flags any downward face steeper than 45deg
from vertical, excluding the face that actually sits on the print bed).
`sonar_encoder_post` needs sliced supports under its arm; see its row above.
`hardware/_render_check.py` renders the full assembly (both sensor configs,
several angles + a close-up on the front sensor mount) to `hardware/_renders/`
-- a real visual check on top of `verify_fit.py`'s numeric one, since a part
can pass every box-overlap check and still look wrong.

The **L298N** motor driver also mounts under the chassis next to the battery — no
printed part needed (its own 37.5 mm hole pattern + M3 into the chassis, or hot
glue).

### Onboard odometry sensors (Change 35)

The controller dead-reckons its pose; open-loop integration of the *commanded*
speeds drifts too far to navigate blind. Two cheap sensors fix it — their
measured quantities are what `sim/rl/world2d.py` integrates, and the exact
same integration recurrence runs in `src/robot/policy_runner.py`, so the sim
and the robot stay identical:

| Sensor | Part | Wiring | Notes |
|---|---|---|---|
| **IMU** (gyro Z → heading) | MPU-6050 / GY-521 breakout | I2C1: SDA=GPIO2, SCL=GPIO3, 3V3, GND — **addr 0x68**, shares the bus with the AS5600 (0x36) | `odometry.py` wakes it, sets DLPF ≈44 Hz, ±250 dps, and averages 1 s at power-on (during the startup spin) to null the bias. |
| **Wheel encoders** (→ forward speed) | Buy the **"TT gearmotor *with* encoder"** variant — same gearbox body, so `motor_mount` is unchanged; it just gains a 6-pin tail | L C1/C2 = GPIO16/20, R C1/C2 = GPIO21/26, +5V, GND | `pigpio` edge callbacks, x2 quadrature decode. Set `ENC_COUNTS_PER_WHEEL_REV` from `python -m src.robot.calibrate` (roll 1.00 m, read the count) and **freeze it**. |

## Swapping sensors (the experiment's one variable)

`lidar_mast` and the `sonar_turret_base` share the **same dovetail front
mount**: a trapezoidal rail printed onto the `deck` (base 10 mm narrowing to
6 mm, 3 mm tall — the taper locks the module down against lifting off, not
just friction), and each module has a matching socket in its base (0.4 mm
oversized per side for a snug slide, not a press fit) that slides on sideways
(±Y) and seats flush. **One M3 self-tapping screw** through the module's
centre and into the rail's own material (which doubles as the screw boss)
stops it walking off under vibration — that's the only fastener.

To change the experimental condition: back out the 1 screw, slide the module
off sideways, slide the other one on (it can only seat one way — the taper
makes misalignment obvious before the screw goes in), re-tighten, re-check
the robot mass (coins in the deck tray), and re-measure the sensor height.
Nothing else on the robot changes — that is the whole point. If you print a
new module, re-run `python hardware/verify_fit.py` first — the dovetail
dimensions live in `hardware/params.py` (`DOVETAIL_*`) and both sockets must
track any change to the rail together.

Both sensors are now **360° spinning scanners**: the LD19 spins its laser, the
turret spins the HC-SR04. Same architecture, different transducer — the encoder
(AS5600) gives the ultrasonic a true rotor angle, the way the LD19 reports its own.

## Material

PLA or PETG, 0.2 mm layers, ≥3 perimeters, ≥25 % infill. ~125 g of filament
total (~$5) — see `FIT_REPORT.md` for per-part mass and print orientation. PETG
for the `sonar_encoder_post` (long cantilever) and if the robot sits in a warm
room. Build volume **250 × 250 × 250 mm** (`deck`, the largest part, is 185 × 100 mm).
