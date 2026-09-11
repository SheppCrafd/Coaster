# Bill of Materials

**Goal: EVERYTHING — robot (chassis + sensors + brain + power + every small
consumable) AND the arena walls — under $300 delivered, one total.** Not two
budgets. The only things this number excludes: the laptop (Miryam, already
owned — trains the network, flashes the SD card), the 3D printer (already
owned), and the filament for the 14 cones (~$10–15, a consumable you already
have a supply of, not a new purchase).

**Honest status: the robot alone (~$248) fits comfortably under $300 — the
coroplast walls, priced for real (not estimated), push the combined total
to ~$341.** See "Grand total" after the arena section for the real numbers
and the options for closing that gap.

The 14 cones themselves are 3D-printed by you — STLs live in
[`../hardware/cones/`](../hardware/cones/), dimensions and the filament rules
in [`course.md`](course.md) / `hardware/cones/README.md`.

Every line below is an **Amazon** purchase. Prices are US, mid-2026, and *will*
drift — treat them as estimates and re-check before ordering. Amazon Prime =
free shipping; add ~8 % sales tax.

---

## Cart — mostly Amazon, ~$248 delivered (the robot alone fits under $300)

A **Raspberry Pi Zero 2 W** is the brain: it reads the LiDAR, reads the
ultrasonic over GPIO, drives the motors, **and logs every run to CSV on the
robot** — cheapest board that still holds the job. Trade-off: it has **no
USB-A**, so the LD19 wires direct to the Pi's GPIO UART (`/dev/serial0`,
`src/robot/sensors.py` `LIDAR_PORT`) instead of through its bundled USB-UART
adapter — see `docs/build-guide.md` §5. Same 512 MB RAM and quad-core A53 @
1 GHz as the Pi 3A+ it replaces, just smaller and cheaper — **confirm the
deploy loop holds ~50 Hz early** (`BUILD.md` Phase 4B).

| # | Item | Qty | Purpose | Est. |
|--:|---|--:|---|--:|
| 1 | **LDROBOT LD19 / D300** 360° DTOF LiDAR kit (incl. USB-UART adapter board, unused) | 1 | The LiDAR condition | **$99** |
| 2 | **Raspberry Pi Zero 2 W** (512 MB, quad-core, Wi-Fi, no USB-A) | 1 | Robot brain + on-board CSV logging | **$18** |
| 3 | microSD 32 GB, A1/C10 (SanDisk/Samsung) | 1 | Pi OS | **$8** |
| 4 | **2WD** smart-car chassis kit — acrylic plate, **2× TT gear motors + 2 rear wheels, 1 free front caster** / universal wheel, 18650×2 holder. **Get the variant with speed/Hall encoders** (Change 35 — onboard odometry needs them) | 1 | Rolling platform | **$18** |
| 5 | **MPU-6050 / GY-521 IMU** breakout (2-pack) | 1 | Blind-deploy odometry (I²C 0x68) | **$5** |
| 6 | L298N dual H-bridge motor driver (2-pack) | 1 | Pi GPIO → motor power | **$7** |
| 7 | HC-SR04 ultrasonic sensor (3-pack) | 1 | The ultrasonic condition (1 on the turret, 2 spare) | **$7** |
| 8 | **FEETECH FS90R** continuous-rotation micro servo | 1 | Spins the HC-SR04 turret 360° | **$6** |
| 9 | **AS5600** magnetic encoder breakout + diametric magnet (2-pack) | 1 | True rotor angle | **$8** |
| 10 | **6-wire 12.5 mm capsule slip ring** | 1 | Carries the HC-SR04's 4 wires across the spin joint | **$10** |
| 11 | USB power bank, 5000 mAh, ≥2.4 A, + short USB cable | 1 | Powers the Pi (separate from motors) | **$7** |
| 12 | 2× 18650 Li-ion cells, protected button-top (~3000 mAh) — reviewed seller only | 1 pr | Motor power (kit holder → L298N) | **$11** |
| 13 | 18650 charger, 2-bay smart | 1 | Recharge between run blocks | **$9** |
| 14 | Jumper wires (M-M/M-F/F-F) + mini breadboard + resistor assortment (need 1 kΩ + 2 kΩ) | 1 kit | Wiring; ECHO divider (5 V → 3.3 V) | **$8** |
| 15 | M2/M2.5/M3/M4 nylon+brass standoff kit + zip ties + double-sided foam tape | 1 | Mounting the Pi, LiDAR, turret, breadboard | **$9** |
| | **Robot parts subtotal** | | | **~$230** |
| | Est. tax (~8 %; Prime shipping $0) | | | **~$18** |
| | **Robot delivered total** | | | **~$248** |

The price that moves the total most: the **LiDAR listing** (Amazon LD19 kits
run $96–130 depending on seller/stock).

**This is not the whole budget** — the arena walls (below) come out of the
same $300, and they're the tight part: **~$44 of headroom** is what's left
once the robot is bought.

### Buy links

**Re-check price and stock before ordering** — Amazon listings and sellers
rotate; every line below is a real product page (no search links), but always
confirm it's still live and the price hasn't moved before buying.

1. **LD19 / D300 LiDAR kit** — order first, longest shipping
   - [youyeetoo FHL-LD19 "Kit with Adapter" — #B0B1QCV4XR](https://www.amazon.com/youyeetoo-D300-Resistant-Raspberry-Tutorial/dp/B0B1QCV4XR)
   - [Waveshare D300 Developer Kit (DTOF LD19) — #B0B3RWKJ1P](https://www.amazon.com/Waveshare-DTOF-LIDAR-LD19-Omni-Directional/dp/B0B3RWKJ1P)
   - [WayPonDEV FHL-LD19 kit — #B0B1V8D36H](https://www.amazon.com/DTOF-D300-Distance-Obstacle-Education/dp/B0B1V8D36H)
2. **Raspberry Pi Zero 2 W** — [#B09NDBJ9QM](https://www.amazon.com/Raspberry-Pi-Zero-2W/dp/B09NDBJ9QM) · alt [#B0C9TW4BNK](https://www.amazon.com/Raspberry-Pi-Zero-2W-Bluetooth/dp/B0C9TW4BNK)
3. **microSD 32 GB A1** — [SanDisk 32GB Ultra microSDHC A1, #B08GY9NYRM](https://www.amazon.com/SanDisk-Ultra-microSDHC-Memory-Adapter/dp/B08GY9NYRM)
4. **2WD chassis kit with encoders** (2 driven wheels + a front caster)
   - [Lheng 2WD — chassis + 2 motors + 2 tyres + 2 speed encoders + universal wheel, #B07RZFKS1J](https://www.amazon.com/Lheng-Chassis-Encoder-Wheels-Arduino/dp/B07RZFKS1J)
   - [diymore 2WD with speed encoder — #B01LWYUQPH](https://www.amazon.com/Diymore-Chassis-Encoder-Battery-Arduino/dp/B01LWYUQPH)
5. **MPU-6050 / GY-521 (2-pack)** — [Ximimark 2Pcs GY-521 MPU-6050, #B07MMZ37PT](https://www.amazon.com/Ximimark-MPU-6050-Accelerometer-Gyroscope-Converter/dp/B07MMZ37PT)
6. **L298N motor driver (2-pack)** — [#B07PFC4RRB](https://www.amazon.com/Controller-Stepper-Arduino-Electric-Projects/dp/B07PFC4RRB)
7. **HC-SR04 (3–5 pack)** — [ELEGOO 5PCS HC-SR04, #B01COSN7O6](https://www.amazon.com/ELEGOO-HC-SR04-Ultrasonic-Distance-MEGA2560/dp/B01COSN7O6)
8. **FEETECH FS90R continuous servo** — [5-pack #B07FVLQ94C](https://www.amazon.com/FEETECH-FS90R-Pack-Continuous-Helicopter/dp/B07FVLQ94C)
9. **AS5600 magnetic encoder + magnet (2-pack)** — [HiLetgo #B09KGWC1PT](https://www.amazon.com/HiLetgo-Magnetic-Encoder-Measurement-Precision/dp/B09KGWC1PT) · [DUTTY #B0DD7B64FB](https://www.amazon.com/AS5600-Magnetic-Encoder-Measurement-Precision/dp/B0DD7B64FB) — get the ~23 × 23 mm board; set `AS5600_MOUNT_PITCH` to its real hole spacing
10. **6-wire 12.5 mm capsule slip ring** — [#B07KNTXYHP](https://www.amazon.com/12-5mm-CIRCUITSx2A-Capsule-Monitor-Robotic/dp/B07KNTXYHP) · [#B0F266B4FZ](https://www.amazon.com/Capsule-Slip-Ring-12-5-Wires/dp/B0F266B4FZ)
11. **USB power bank (5000 mAh, ≥2.4 A)** — ["The Smallest" 5000mAh 2.4A slim power bank, #B083CWSXPW](https://www.amazon.com/Smallest-5000mAh-Portable-Charger-Compatible/dp/B083CWSXPW)
12. **18650 ×2, protected button-top** — [QOJH 2-Pack 3.7V 3000mAh button-top, #B0D7ZXS6V2](https://www.amazon.com/QOJH-18650-Rechargeable-Headlamp-Flashlight/dp/B0D7ZXS6V2) — confirm "protected" (built-in PCB) at checkout; reviewed seller only, counterfeits are common (`safety.md`)
13. **18650 charger (2-bay)** — [XTAR official store](https://www.amazon.com/stores/XTARUSOfficial/page/0A3642B2-ADA4-42EA-8EAF-2A2A1FF393B1) · alt [Universal 2-Bay Smart Charger, #B09PL3PFMP](https://www.amazon.com/Battery-Universal-Rechargeable-Batteries-Compatible/dp/B09PL3PFMP)
14. **Jumper wire + breadboard + resistor kit** — [REXQualis Electronics Basic Kit, #B078XV3RK2](https://www.amazon.com/REXQualis-Electronics-Breadboard-Resistor-Raspberry/dp/B078XV3RK2) (any ~1:2 divider, 1–20 kΩ, works)
15. **Standoffs** — [Glarks 400pcs M2/M2.5/M3/M4 nylon+brass standoff kit, #B0B3LWQLS2](https://www.amazon.com/Glarks-Standoffs-Assortment-Motherboard-Standoff/dp/B0B3LWQLS2) — this design actually uses all three: M2 (AS5600/servo), M2.5 (Pi/IMU), M3 (LiDAR mount/L298N/front mount); a kit missing M2.5 (like most M2/M3/M4-only kits) won't cover it
16. **Zip ties + double-sided foam tape** — [LASUS zip tie mounts, #B000BSJHLE](https://www.amazon.com/LASUS-Zip-Tie-Mount-Pack/dp/B000BSJHLE) · [XFasten foam mounting tape, #B01MA529B0](https://www.amazon.com/XFasten-Double-Mounting-1-Inch-150-Inch/dp/B01MA529B0)

Reference datasheets (for the write-up, not for buying):
[LD19 datasheet + manual (Elecrow PDF)](https://www.elecrow.com/download/product/SLD06360F/LD19_Datasheet_V1.0.pdf) ·
[HC-SR04 hookup (SparkFun)](https://learn.sparkfun.com/tutorials/hc-sr04-ultrasonic-sensor-hookup-guide) ·
[AS5600 datasheet (ams-OSRAM)](https://ams-osram.com/products/sensor-solutions/position-sensors/ams-as5600-position-sensor).

### Notes on the cart

- **Two separate power sources on purpose.** Motors are electrically noisy; a
  brown-out will reset the Pi mid-run. Pi runs off the USB power bank; motors run
  off the 18650 pack through the L298N. **Tie all grounds together** (Pi GND ↔
  L298N GND ↔ battery −).
- **Raspberry Pi Zero 2 W, not a Pi 4.** Cheapest board that still runs full
  Raspberry Pi OS with SD-card logging. No USB-A, so the LD19 wires straight to
  the GPIO UART instead of through its bundled adapter (`docs/build-guide.md`
  §5) — no extra part, just different wiring. 512 MB RAM and a 1 GHz quad-core
  are the cost: run the `BUILD.md` Phase 4B "holds ~50 Hz on the Pi" dry-run
  before committing to it. Multi-packs (IMU, L298N, HC-SR04, AS5600) are cheaper
  per unit than singles and give spares — that's why they're in the cart.
- **LiDAR first.** Amazon LD19 kits ship from overseas sellers and can take
  1–3 weeks. Order it the day you start.
- The chassis kit's **18650×2 holder** feeds the L298N directly (~7.4 V nominal).
  If your 2WD kit ships with a 4×AA holder instead, buy an 18650×2 holder (~$3) —
  alkaline AAs sag too hard under four motors for repeatable speed.
- **RPLIDAR C1** (~$85–95) is a fine substitute for the LD19 if you find a better
  price — same idea, well supported.

---

## 3D-printed parts (≈ $4 of filament)

Seven printed parts mount the sensors and Pi, generated and fit-checked in
[`../hardware/`](../hardware/) (`python hardware/generate.py` then
`python hardware/verify_fit.py`). ~PLA/PETG at ≥3 walls, 0.2 mm layers, no
supports; ~$3–4 of filament on the printer you already have. STLs: `deck`,
`lidar_mast`, `sonar_turret_base`, `sonar_turret_rotor`, `sonar_encoder_post`,
`battery_clip`, `imu_bracket`. See `hardware/FIT_REPORT.md` for per-part mass and
print orientation.

**The 14 cones are yours to design and print** — the repo only stores the STLs
you deliver, in [`../hardware/cones/`](../hardware/cones/). They must all be
identical and hit the dimensions in [`course.md`](course.md); they are course
props, not robot parts, so `verify_fit.py` does not touch them.

---

## Arena — coroplast walls

The course is a sealed box: coroplast (corrugated plastic) walls on all four
sides of the 20 × 12 ft tape outline (`docs/course.md`,
`docs/experiment-design.md`). Perimeter = 64 linear ft. Sheet area is fixed
(24"×36" = 864 sq in) regardless of how it's cut, so **sheets needed =
768" ÷ (864 ÷ wall-height-in)** — height is the only real lever on cost.

**Not Amazon — Home Depot, in-store or delivered, real verified prices.**
Full 4×8 ft sheets are priced for sign shops even at Home Depot ($28.91+ per
sheet in a 10-pack); their **single 24"×36" sheet, real price $10.78/sheet**,
is the actual best per-dollar option in small quantity.

| Wall height | Sheets (halve the 24" side → two 12"-run strips/sheet, or match the height) | Real cost + tax |
|--:|--:|--:|
| 12" (30 cm) — 3.2× the 95 mm sensor plane | 11 | **~$128** |
| 9" (23 cm) — 2.4× margin | 8 | **~$93** |
| 6" (15 cm) — 1.6× margin, thin | 6 | **~$70** |

**None of these fit under $300 combined with the robot cart at any
reasonable margin** — this is a real, corrected finding (an earlier pass
through this math had an arithmetic error; these numbers are checked twice).
Real Coroplast pricing is simply higher than a from-scratch build like this
can absorb inside $300 total while keeping a genuine wall. Options, most to
least preferred:
1. **Accept a total over $300** for the arena piece specifically — walls are
   a one-time cost, not per-build; ~$93 (9") or ~$128 (12") on top of the
   ~$248 robot is the honest number.
2. **Reuse/scrounge material** — real cardboard moving boxes taped into
   panels, an existing appliance box, storm-window plastic sheeting — cuts
   this line to near $0 but isn't coroplast-grade rigid or reusable.
3. **A local sign/hardware store's loose 4×8 sheets**, cash/in-person —
   often beats even Home Depot's per-sheet price, just not a linkable "add
   to cart."

**The floor is assumed already-owned** (a garage, gym, or basement hard
floor) — not a purchase. The course needs a **hard** floor, not cardboard or
paper: `docs/procedure.md` calls for a rigid or thin-hard surface under the
tape so it doesn't wrinkle, snag a wheel, or bias odometry.

## Grand total

| | Est. |
|---|--:|
| Robot, delivered (cart above) | ~$248 |
| Arena walls, 9" (real price, Home Depot, 8 sheets) | ~$93 |
| **Everything, delivered** | **~$341** |

**Over $300** — see the options above. The robot alone (~$248) fits well
under budget on its own; it's specifically the coroplast walls that push the
combined total past $300 once priced for real, not the robot build. Excluded
from every number here (already owned, not a purchase): the laptop
(Miryam), the 3D printer, and the filament for the 14 cones.

---

## What you also need but probably already own (─ $0)

- The **laptop** — flashes the SD card, connects to the robot over SSH, runs
  `analysis/analyze.py`, **and trains the localisation network** (`sim/rl/`,
  PyTorch CPU, ~35–50 min per sensor). **No GPU, no cloud, no extra spend.**
- A **phone + tripod / high shelf** overlooking the whole course for the run video.
- A **ruler or tape measure** placed in the camera frame as a scale reference.
- **Painter's tape** (a lot — the course outline is 20 × 12 ft) + a permanent marker.

### The course (see `docs/course.md`)

- **~240 sq ft of flat indoor floor**, 20 × 12 ft clear (gym, hallway, garage,
  cleared room). The biggest logistical ask of the project — line it up before
  ordering parts.
- **14 identical printed cones** — your design, STLs in `hardware/cones/`,
  dimensions per `docs/course.md`. Cone type is a fixed property of the course,
  not a variable, so they only have to be identical to each other.
- A **lux meter** — a free phone light-meter app is acceptable; note which one.
- A **multimeter** or the batteries' own readout to check the 7.2–8.0 V band.
- A **kitchen scale** to match robot mass across the two sensor builds.

---

## Buying order

1. **LiDAR** — longest lead time. Order the day you start.
2. **Pi Zero 2 W + microSD** — so you can set up the OS while other parts ship.
3. **Chassis kit + L298N + power** — the mechanical build.
4. **HC-SR04 + FS90R + AS5600 + slip ring + IMU + wiring kit + standoffs** — one order.

Keep every receipt in `docs/` (a `receipts/` folder) so the running spend log
below reflects actual cost against the $300 budget.

## Running spend log

Fill this in with **actual** prices as orders arrive:

| Date | Item | Vendor | Actual $ (incl. tax/ship) | Running total |
|---|---|---|--:|--:|
| | | | | |
| | | | | |

Target ceiling: **$300.00**
