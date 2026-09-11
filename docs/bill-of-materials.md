# Bill of Materials

**Goal: EVERYTHING — robot (chassis + sensors + brain + power + every small
consumable) AND the arena walls — under $300 delivered, one total.** Not two
budgets. The only things this number excludes: the laptop (Miryam, already
owned — trains the network, flashes the SD card), the 3D printer (already
owned), and the filament for the 14 cones (~$10–15, a consumable you already
have a supply of, not a new purchase). See "Grand total" at the bottom of the
cart, and again after the arena section.

The 14 cones themselves are 3D-printed by you — STLs live in
[`../hardware/cones/`](../hardware/cones/), dimensions and the filament rules
in [`course.md`](course.md) / `hardware/cones/README.md`.

Every line below is an **Amazon** purchase. Prices are US, mid-2026, and *will*
drift — treat them as estimates and re-check before ordering. Amazon Prime =
free shipping; add ~8 % sales tax.

---

## Cart — all Amazon, under $300 (~$262 delivered)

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
| 11 | USB power bank, 5000 mAh, ≥2.4 A, + short USB cable | 1 | Powers the Pi (separate from motors) | **$8** |
| 12 | 2× 18650 Li-ion cells, protected button-top (~3000 mAh) — reviewed seller only | 1 pr | Motor power (kit holder → L298N) | **$13** |
| 13 | 18650 charger, 2-bay smart | 1 | Recharge between run blocks | **$10** |
| 14 | Jumper wires (M-M/M-F/F-F) + mini breadboard + resistor assortment (need 1 kΩ + 2 kΩ) | 1 kit | Wiring; ECHO divider (5 V → 3.3 V) | **$10** |
| 15 | M2/M2.5/M3 nylon standoff kit + zip ties + double-sided foam tape | 1 | Mounting the Pi, LiDAR, turret, breadboard | **$10** |
| | **Robot parts subtotal** | | | **~$237** |
| | Est. tax (~8 %; Prime shipping $0) | | | **~$19** |
| | **Robot delivered total** | | | **~$256** |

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
`docs/experiment-design.md`). **9" (23 cm) tall** — comfortably above the
95 mm sensor plane (2.4×) and the ≥20 cm minimum, sized down from an earlier
12" plan specifically so the whole run fits one 10-pack instead of needing a
bigger, pricier multi-pack. **4mm thick** — thin enough to cut with
scissors/a utility knife, thick enough to stand on its own. Perimeter =
64 linear ft. No tape needed if you already have some (painter's or packing
tape both work for the seams).

Full 4×8 ft (48"×96") sheets aren't a normal small-quantity Amazon item — the
only 4×8 listings found are sign-shop 10-packs at business-supply prices. A
24"×36" multi-pack is the practical buy: each sheet cut into **four 9"×24"
strips** (cut the 36" side into quarters) gives 96" of wall per sheet.
768" ÷ 96" = **exactly 8 sheets** — one 10-pack, 2 sheets spare for mistakes.

| # | Item | Qty | Est. |
|--:|---|--:|--:|
| A1 | **BOX USA Plastic Corrugated Sheets, 24"×36", Black, Pack of 10** — [#B01D27AXAY](https://www.amazon.com/BOX-USA-BPCS2436B-Plastic-Sheets/dp/B01D27AXAY) | 1 (10 sheets, 8 needed) | **unverified — see below** |

**I could not get a live Amazon price for this listing** — Amazon blocks
automated price lookups from here, and search results don't surface it
either. Real, working ASIN (industrial packaging brand, not a novelty
"yard sign" pack, so it should undercut consumer-branded multi-packs like
VAIIGO/Aneco on a per-sheet basis) — but **check the price the moment you
open it**, before adding to cart. Budget math below assumes this line comes
in at or under the ~$44 of headroom left after the robot cart.

**If it's over ~$44**, in order of preference:
1. Cut wall height again, to 6" (36 ÷ 6 = 6 strips/sheet × 24" = 144"/sheet →
   only **6 sheets** needed) — still 63 mm above the sensor plane, thinner
   margin but workable, and 6 sheets is cheaper than 8 from most multi-packs.
2. Check a local hardware/sign store for loose 4×8 sheets — often a few
   dollars a sheet, cheaper per-sqft than any Amazon multi-pack, just not an
   "add to cart" link.
3. Drop [robot cart](#cart--all-amazon-under-300) line 12 (18650 cells) to a
   single reviewed 2-pack instead of a spare-inclusive one, or line 14/15
   (wiring kit / standoffs) to whatever's already in a parts drawer — a few
   more dollars of headroom each.

**The floor is assumed already-owned** (a garage, gym, or basement hard
floor) — not a purchase. The course needs a **hard** floor, not cardboard or
paper: `docs/procedure.md` calls for a rigid or thin-hard surface under the
tape so it doesn't wrinkle, snag a wheel, or bias odometry.

## Grand total

| | Est. |
|---|--:|
| Robot, delivered (cart above) | ~$256 |
| Arena walls (A1, unverified — see above) | ≤ ~$44 to stay in budget |
| **Everything, delivered** | **≤ $300** |

Excluded from this number (already owned, not a purchase): the laptop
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
