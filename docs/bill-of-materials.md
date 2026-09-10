# Bill of Materials

**Goal: the whole build — robot (chassis + sensors + brain + power) plus every
consumable — under $300 delivered.** The 14 cones are not in this budget: they
are 3D-printed by you (~$10–15 of filament for all 14 — hollow, ≤ ~50 g each;
STLs live in [`../hardware/cones/`](../hardware/cones/), dimensions and the
filament rules in [`course.md`](course.md) / `hardware/cones/README.md`).

Every line below is an **Amazon** purchase. Prices are US, mid-2026, and *will*
drift — treat them as estimates and re-check before ordering. Amazon Prime =
free shipping; add ~8 % sales tax.

---

## Cart — all Amazon, under $300 (~$284 delivered)

A **Raspberry Pi 3 Model A+** is the brain: it reads the LiDAR over USB, reads
the ultrasonic over GPIO, drives the motors, **and logs every run to CSV on the
robot**. It keeps a full-size USB-A port (so the LD19's bundled USB-UART adapter
plugs straight in) at a fraction of a Pi 4's street price. Trade-off: 512 MB RAM
and a slower core — **confirm the deploy loop holds ~50 Hz early** (`BUILD.md`
Phase 4B). If the 3A+ can't be had near list price, a **Pi Zero 2 W** (~$18) is
the fallback — but it needs the LD19 wired to the GPIO UART (`/dev/serial0`)
instead of USB.

| # | Item | Qty | Purpose | Est. |
|--:|---|--:|---|--:|
| 1 | **LDROBOT LD19 / D300** 360° DTOF LiDAR kit (incl. USB-UART adapter board) | 1 | The LiDAR condition | **$99** |
| 2 | **Raspberry Pi 3 Model A+** (512 MB, quad-core, USB-A, Wi-Fi) | 1 | Robot brain + on-board CSV logging | **$40** |
| 3 | microSD 32 GB, A1/C10 (SanDisk/Samsung) | 1 | Pi OS | **$8** |
| 4 | **2WD** smart-car chassis kit — acrylic plate, **2× TT gear motors + 2 rear wheels, 1 free front caster** / universal wheel, 18650×2 holder. **Get the variant with speed/Hall encoders** (Change 35 — onboard odometry needs them) | 1 | Rolling platform | **$18** |
| 5 | **MPU-6050 / GY-521 IMU** breakout (2-pack) | 1 | Blind-deploy odometry (I²C 0x68) | **$5** |
| 6 | L298N dual H-bridge motor driver (2-pack) | 1 | Pi GPIO → motor power | **$7** |
| 7 | HC-SR04 ultrasonic sensor (3-pack) | 1 | The ultrasonic condition (1 on the turret, 2 spare) | **$7** |
| 8 | **FEETECH FS90R** continuous-rotation micro servo | 1 | Spins the HC-SR04 turret 360° | **$6** |
| 9 | **AS5600** magnetic encoder breakout + diametric magnet (2-pack) | 1 | True rotor angle | **$8** |
| 10 | **6-wire 12.5 mm capsule slip ring** | 1 | Carries the HC-SR04's 4 wires across the spin joint | **$10** |
| 11 | USB power bank, 10000 mAh, ≥2.4 A, + short USB cable | 1 | Powers the Pi (separate from motors) | **$12** |
| 12 | 2× 18650 Li-ion cells, protected button-top (~3000 mAh) — reviewed seller only | 1 pr | Motor power (kit holder → L298N) | **$13** |
| 13 | 18650 charger, 2-bay smart | 1 | Recharge between run blocks | **$10** |
| 14 | Jumper wires (M-M/M-F/F-F) + mini breadboard + resistor assortment (need 1 kΩ + 2 kΩ) | 1 kit | Wiring; ECHO divider (5 V → 3.3 V) | **$10** |
| 15 | M2/M2.5/M3 nylon standoff kit + zip ties + double-sided foam tape | 1 | Mounting the Pi, LiDAR, turret, breadboard | **$10** |
| | **Parts subtotal** | | | **~$263** |
| | Est. tax (~8 %; Prime shipping $0) | | | **~$21** |
| | **Delivered total** | | | **~$284** — ~$16 under the $300 ceiling |

The two prices that move the total most: the **LiDAR listing** (Amazon LD19 kits
run $96–130 depending on seller/stock) and any **markup on the Pi 3A+**. If both
come in high, drop to the Pi Zero 2 W (line 2) to stay under $300.

### Buy links

**Re-check price and stock before ordering** — Amazon listings and sellers
rotate. `🔎` = interchangeable commodity part; open the search, sort by reviews,
pick one.

1. **LD19 / D300 LiDAR kit** — order first, longest shipping
   - [youyeetoo FHL-LD19 "Kit with Adapter" — #B0B1QCV4XR](https://www.amazon.com/youyeetoo-D300-Resistant-Raspberry-Tutorial/dp/B0B1QCV4XR)
   - [Waveshare D300 Developer Kit (DTOF LD19) — #B0B3RWKJ1P](https://www.amazon.com/Waveshare-DTOF-LIDAR-LD19-Omni-Directional/dp/B0B3RWKJ1P)
   - [WayPonDEV FHL-LD19 kit — #B0B1V8D36H](https://www.amazon.com/DTOF-D300-Distance-Obstacle-Education/dp/B0B1V8D36H)
2. **Raspberry Pi 3 Model A+** — [#B07KKBCXLY](https://www.amazon.com/Raspberry-Pi-3-Computer-Board/dp/B07KKBCXLY) · 🔎 [search](https://www.amazon.com/s?k=raspberry+pi+3+model+a%2B) · fallback: 🔎 [Pi Zero 2 W](https://www.amazon.com/s?k=raspberry+pi+zero+2+w)
3. **microSD 32 GB A1** — 🔎 [SanDisk 32GB Ultra microSDHC A1](https://www.amazon.com/s?k=sandisk+32gb+ultra+microsdhc+a1)
4. **2WD chassis kit with encoders** (2 driven wheels + a front caster)
   - [EMOZNY Emo 2WD — chassis + 2 motors + 2 tyres + 2 encoders + universal wheel, #B01LXY7CM3](https://www.amazon.com/Smart-Chassis-Motors-Encoder-Battery/dp/B01LXY7CM3)
   - [diymore 2WD with speed encoder — #B01LWYUQPH](https://www.amazon.com/Diymore-Chassis-Encoder-Battery-Arduino/dp/B01LWYUQPH)
   - 🔎 [2WD smart robot car chassis encoder](https://www.amazon.com/s?k=2WD+smart+robot+car+chassis+encoder)
5. **MPU-6050 / GY-521 (2-pack)** — 🔎 [HiLetgo GY-521 MPU-6050 2 pack](https://www.amazon.com/s?k=hiletgo+gy-521+mpu6050+2+pack)
6. **L298N motor driver (2-pack)** — [#B07PFC4RRB](https://www.amazon.com/Controller-Stepper-Arduino-Electric-Projects/dp/B07PFC4RRB)
7. **HC-SR04 (3–5 pack)** — 🔎 [HC-SR04 ultrasonic sensor 5 pack](https://www.amazon.com/s?k=HC-SR04+ultrasonic+sensor+5+pack)
8. **FEETECH FS90R continuous servo** — [5-pack #B07FVLQ94C](https://www.amazon.com/FEETECH-FS90R-Pack-Continuous-Helicopter/dp/B07FVLQ94C) · 🔎 [single FS90R](https://www.amazon.com/s?k=FEETECH+FS90R+continuous+rotation+servo)
9. **AS5600 magnetic encoder + magnet (2-pack)** — [HiLetgo #B09KGWC1PT](https://www.amazon.com/HiLetgo-Magnetic-Encoder-Measurement-Precision/dp/B09KGWC1PT) · [DUTTY #B0DD7B64FB](https://www.amazon.com/AS5600-Magnetic-Encoder-Measurement-Precision/dp/B0DD7B64FB) — get the ~23 × 23 mm board; set `AS5600_MOUNT_PITCH` to its real hole spacing
10. **6-wire 12.5 mm capsule slip ring** — [#B07KNTXYHP](https://www.amazon.com/12-5mm-CIRCUITSx2A-Capsule-Monitor-Robotic/dp/B07KNTXYHP) · [#B0F266B4FZ](https://www.amazon.com/Capsule-Slip-Ring-12-5-Wires/dp/B0F266B4FZ)
11. **USB power bank (10000 mAh, ≥2.4 A)** — 🔎 [slim 10000mAh USB-C power bank](https://www.amazon.com/s?k=10000mAh+slim+power+bank+usb+c)
12. **18650 ×2, protected button-top** — 🔎 [protected button-top 3000mAh 2 pack](https://www.amazon.com/s?k=18650+protected+button+top+3000mah+2+pack). ⚠ reviewed seller only — counterfeits are common (`safety.md`)
13. **18650 charger (2-bay)** — [XTAR official store](https://www.amazon.com/stores/XTARUSOfficial/page/0A3642B2-ADA4-42EA-8EAF-2A2A1FF393B1) · 🔎 [2-bay 18650 smart charger](https://www.amazon.com/s?k=18650+battery+charger+2+bay+smart)
14. **Jumper wire + breadboard + resistor kit** — 🔎 [breadboard jumper wires resistor kit](https://www.amazon.com/s?k=breadboard+jumper+wires+resistor+kit) (any ~1:2 divider, 1–20 kΩ, works)
15. **Standoffs / zip ties / tape** — 🔎 [M2 M2.5 M3 nylon standoff assortment kit](https://www.amazon.com/s?k=m2+m2.5+m3+nylon+standoff+assortment+kit) · 🔎 [zip ties + double-sided foam tape](https://www.amazon.com/s?k=double+sided+foam+mounting+tape)

Reference datasheets (for the write-up, not for buying):
[LD19 datasheet + manual (Elecrow PDF)](https://www.elecrow.com/download/product/SLD06360F/LD19_Datasheet_V1.0.pdf) ·
[HC-SR04 hookup (SparkFun)](https://learn.sparkfun.com/tutorials/hc-sr04-ultrasonic-sensor-hookup-guide) ·
[AS5600 datasheet (ams-OSRAM)](https://ams-osram.com/products/sensor-solutions/position-sensors/ams-as5600-position-sensor).

### Notes on the cart

- **Two separate power sources on purpose.** Motors are electrically noisy; a
  brown-out will reset the Pi mid-run. Pi runs off the USB power bank; motors run
  off the 18650 pack through the L298N. **Tie all grounds together** (Pi GND ↔
  L298N GND ↔ battery −).
- **Raspberry Pi 3 Model A+, not a Pi 4.** It keeps a real USB-A port (LD19
  adapter plugs straight in — no wiring change) and runs full Raspberry Pi OS
  with SD-card logging. 512 MB RAM and a 1.4 GHz core are the cost: run the
  `BUILD.md` Phase 4B "holds ~50 Hz on the Pi" dry-run before committing to it.
  Multi-packs (IMU, L298N, HC-SR04, AS5600) are cheaper per unit than singles and
  give spares — that's why they're in the cart.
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
2. **Pi 3A+ + microSD** — so you can set up the OS while other parts ship.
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
