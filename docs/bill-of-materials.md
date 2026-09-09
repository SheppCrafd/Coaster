# Bill of Materials

**Goal: the robot (chassis + sensors + brain + power) under $300 delivered.**

Prices are US, mid-2026, and *will* drift — treat them as estimates and re-check
before ordering. Add ~8–10% sales tax on US orders and check each store's
shipping.

> **Course cost is separate.** The hero course needs 14 identical traffic cones
> (~$55–100 for real 18 in cones) and ~240 sq ft of floor. Borrow the cones, or
> use 14 matched weighted cups, to keep the *total* near $300 — the $300 target
> is the robot itself. See `docs/course.md` and the course section below.

---

## Recommended cart — "safe under $300" (~$276 delivered)

Raspberry Pi as the brain. It reads the LiDAR over USB, reads the ultrasonic over
GPIO, drives the motors, **and logs every run to CSV on the robot** — which makes
data collection far less error-prone.

| # | Item | Qty | Purpose | Est. price |
|--:|---|--:|---|--:|
| 1 | **LDROBOT LD19 / D300** 360° DTOF LiDAR (incl. USB-UART adapter board) | 1 | The LiDAR condition | **$99** |
| 2 | **Raspberry Pi 4 Model B, 2 GB** | 1 | Robot brain (2 GB is plenty — no ROS, no vision) | **$55** |
| 3 | microSD card 32 GB, A1/C10 (SanDisk/Samsung) | 1 | Pi OS | **$8** |
| 4 | 4WD robot car chassis kit — acrylic plate, 4× TT gear motors, 4 wheels, hardware, 18650×2 battery holder. **Get the variant with Hall wheel encoders** (Change 35 — onboard odometry needs them) | 1 | Rolling platform | **$18–24** |
| 4b | **MPU-6050 / GY-521 IMU breakout** (Change 35 — turn-rate for the onboard motion estimate; shares the I²C bus, addr 0x68) | 1 | Blind-deploy odometry | **$3** |
| 5 | L298N dual H-bridge motor driver board | 1 | Pi GPIO → motor power | **$5** |
| 6 | HC-SR04 ultrasonic sensor (3-pack) | 1 | The ultrasonic condition (1 on the spinning turret, 2 spare) | **$8** |
| 7 | **Continuous-rotation micro servo** (FS90R or continuous SG90) | 1 | Spins the HC-SR04 turret 360° | **$5** |
| 8 | **AS5600 magnetic encoder breakout** (+ diametric magnet, usually included) | 1 | True rotor angle — the analogue of the LD19's own angle output | **$4** |
| 9 | **6-wire 12.5 mm capsule slip ring** | 1 | Carries the HC-SR04's 4 wires across the spinning joint | **$9** |
| 10 | USB power bank, 5000 mAh, ≥2.4 A output, + short USB-C cable | 1 | Powers the Pi (separate from motors) | **$12** |
| 11 | 2× 18650 Li-ion cells (protected button-top, ~3000 mAh) | 1 pr | Motor power (into the kit's holder → L298N) | **$6** |
| 12 | 18650 charger (2-bay smart charger) | 1 | Recharge between run blocks | **$9** |
| 13 | Jumper wires (M-M, M-F, F-F), mini breadboard, resistor assortment (need 1 kΩ + 2 kΩ) | 1 kit | Wiring; resistor divider on HC-SR04 ECHO (5 V → 3.3 V) | **$10** |
| 14 | Zip ties, double-sided foam tape, spare M3 nylon standoffs | 1 | Mounting the Pi, LiDAR, turret, breadboard | **$6** |
| | **Parts subtotal** | | | **~$254** |
| | Est. tax + shipping on US items | | | **~$22** |
| | **Delivered total** | | | **~$276** — leaves ~$24 under the $300 ceiling |

### Buy links

**Verified 2026-09-01** — each concrete product link below was fetched and
confirmed to be a live page for the right product with a working buy button,
except where marked ⚠ (bot-blocked page, or out of stock). Search links (`🔎`)
are for interchangeable commodity parts — open, sort by reviews, pick one.
Prices drift; re-check before ordering.

1. **LD19 / D300 LiDAR** (buy first — longest shipping)
   - ✅ [OZRobotics — Hiwonder LD19 D300 kit, **$110.99**, Add to Cart](https://ozrobotics.com/shop/ld19-d300-lidar-developer-kit-360-dtof-laser-scanner-support-ros1-ros2-raspberry-pi-jetson-nano/) (ships from China)
   - ✅ [Newegg #1W7-00T2-022S4, **$115.63**, Add to Cart](https://www.newegg.com/p/1W7-00T2-022S4) (marketplace seller *heimakeji*, ships from China)
   - ✅ [Amazon — youyeetoo FHL-LD19 "Kit with Adapter"](https://www.amazon.com/youyeetoo-D300-Resistant-Raspberry-Tutorial/dp/B0B1QCV4XR) (real listing; price/cart render in-browser)
   - ⚠ [AliExpress LDROBOT store ~$99](https://www.aliexpress.com/item/1005003012681021.html) — cheapest, but the page blocks automated checks; verify it yourself
   - ⚠ [Waveshare DTOF LIDAR LD19](https://www.waveshare.com/dtof-lidar-ld19.htm) — real product, site blocks bots so unverified here
   - Substitute: [RPLIDAR C1](https://www.slamtec.com/en/C1)
2. **Raspberry Pi 4 Model B, 2 GB**
   - ✅ [PiShop.us — **$55**, in stock, Add to Cart](https://www.pishop.us/product/raspberry-pi-4-model-b-2gb/)
   - ✅ [CanaKit — "Pi 4 2GB Board Only", **$55**, Add to Cart](https://www.canakit.com/raspberry-pi-4-2gb.html)
   - ⚠ [Adafruit #4292](https://www.adafruit.com/product/4292) — real, **out of stock** ($63.25) as of the check
   - ⚠ [Vilros](https://vilros.com/products/raspberry-pi-4-model-b-1) — 2 GB $61.05, variants showing sold-out
3. **microSD 32 GB** — 🔎 [SanDisk 32GB Ultra microSDHC A1](https://www.amazon.com/s?k=sandisk+32gb+ultra+microsdhc+a1)
4. **4WD chassis kit** (any with 4× TT motors + ~65 mm wheels)
   - ✅ [Amazon — YonPhsy 4WD chassis, 256×150 mm, 4× TT + 65 mm wheels](https://www.amazon.com/Robot-Chassis-Smart-Arduino-Raspberry/dp/B0DSBQNCGG)
   - ✅ [Amazon — "Robot Chassis 4WD ... 4 TT Motor"](https://www.amazon.com/Robot-Chassis-Motor-Arduino-Raspberry/dp/B07F759T89)
   - 🔎 [with wheel encoders](https://www.amazon.com/s?k=4WD+robot+car+chassis+kit+TT+motor+encoder) (nice-to-have, not required)
5. **L298N motor driver** — ✅ [Amazon 2-pack #B07PFC4RRB (real listing)](https://www.amazon.com/Controller-Stepper-Arduino-Electric-Projects/dp/B07PFC4RRB) · 🔎 [search](https://www.amazon.com/s?k=L298N+motor+driver+module)
6. **HC-SR04 ultrasonic (3-pack)** — ✅ [SparkFun SEN-15569, single 5 V, **$5.25**, in stock, Add to Cart](https://www.sparkfun.com/products/15569) · 🔎 [Amazon 3–5 packs](https://www.amazon.com/s?k=HC-SR04+ultrasonic+sensor+5+pack)
7. **FS90R continuous-rotation micro servo**
   - ✅ [Adafruit #2442, **$7.50**, in stock, Add to Cart](https://www.adafruit.com/product/2442)
   - ✅ [Pololu #2820, **$9.82**, Add to Cart](https://www.pololu.com/product/2820)
   - 🔎 [Amazon — FEETECH FS90R 5-pack #B07FVLQ94C](https://www.amazon.com/FEETECH-FS90R-Pack-Continuous-Helicopter/dp/B07FVLQ94C)
8. **AS5600 magnetic encoder** (get the common **~23 × 23 mm** module — the printed
   gantry is sized for it; set `AS5600_MOUNT_PITCH` to its real hole spacing)
   - ✅ [Amazon — HiLetgo 2-pack AS5600 (w/ magnet), 12-bit I2C](https://www.amazon.com/HiLetgo-Magnetic-Encoder-Measurement-Precision/dp/B09KGWC1PT)
   - ✅ [Amazon — DUTTY 2-pack AS5600 (w/ magnet)](https://www.amazon.com/AS5600-Magnetic-Encoder-Measurement-Precision/dp/B0DD7B64FB)
   - alt: [Adafruit #6357 AS5600 STEMMA QT](https://www.adafruit.com/product/6357) (smaller board — re-measure the gantry recess)
9. **6-wire 12.5 mm capsule slip ring** (only 4 wires used: HC-SR04 VCC/TRIG/ECHO/GND)
   - ✅ [Amazon — 12.5 mm 6-wire 2 A capsule slip ring #B07KNTXYHP](https://www.amazon.com/12-5mm-CIRCUITSx2A-Capsule-Monitor-Robotic/dp/B07KNTXYHP)
   - ✅ [Amazon — OD 12.5 mm 6-wire 2 A #B0F266B4FZ](https://www.amazon.com/Capsule-Slip-Ring-12-5-Wires/dp/B0F266B4FZ)
10. **USB power bank (5000 mAh+, ≥2.4 A)** — 🔎 [slim 10000 mAh USB-C power bank](https://www.amazon.com/s?k=10000mAh+slim+power+bank+usb+c)
11. **18650 cells ×2 (protected, button-top)** — 🔎 [protected button-top 3000 mAh 2-pack](https://www.amazon.com/s?k=18650+protected+button+top+3000mah+2+pack). ⚠ buy from a reviewed seller — counterfeits are common (`safety.md`)
12. **18650 charger (2-bay)** — [XTAR official Amazon store](https://www.amazon.com/stores/XTARUSOfficial/page/0A3642B2-ADA4-42EA-8EAF-2A2A1FF393B1) · 🔎 [2-bay 18650 smart charger](https://www.amazon.com/s?k=18650+battery+charger+2+bay+smart)
13. **Jumper wire + breadboard + resistor kit** — 🔎 [breadboard jumper wires resistor kit](https://www.amazon.com/s?k=breadboard+jumper+wires+resistor+kit) (a 1 kΩ + 2 kΩ pair makes the ECHO divider; any ~1:2 ratio, 1–20 kΩ, works)
14. **Standoffs / zip ties / tape** — 🔎 [M2/M2.5/M3 nylon standoff kit](https://www.amazon.com/s?k=m2+m2.5+m3+nylon+standoff+assortment+kit) · zip ties + double-sided foam tape from any hardware store

Reference datasheets (for the write-up, not for buying):
[LD19 datasheet + manual (Elecrow PDF)](https://www.elecrow.com/download/product/SLD06360F/LD19_Datasheet_V1.0.pdf) ·
[HC-SR04 hookup (SparkFun)](https://learn.sparkfun.com/tutorials/hc-sr04-ultrasonic-sensor-hookup-guide) ·
[AS5600 datasheet (ams-OSRAM)](https://ams-osram.com/products/sensor-solutions/position-sensors/ams-as5600-position-sensor).

### Notes on the recommended cart

- **Two separate power sources on purpose.** Motors are electrically noisy; a
  brown-out will reset the Pi mid-run. Pi runs off the USB power bank; motors run
  off the 18650 pack through the L298N. **Tie all grounds together** (Pi GND ↔
  L298N GND ↔ battery −).
- **LiDAR from AliExpress** is the single biggest saving (~$16 + no US sales tax).
  It fits the 1–2 month timeline. If you're tight on time, pay the ~$110 US price
  and cut elsewhere (skip the 3-pack HC-SR04, use one for $3).
- The chassis kit's included **18650×2 holder** feeds the L298N directly (~7.4 V
  nominal). If your kit ships with a 4×AA holder instead, buy an 18650×2 holder
  (~$3) — alkaline AAs sag too hard under four motors to give repeatable speed.
- **RPLIDAR C1** (~$85–95) is a fine substitute for the LD19 if you find a better
  price — same idea, well supported.

---

## Lower-cost cart — "Path B" (~$185 delivered)

Swap the Raspberry Pi for an **ESP32**. Saves ~$75, but:

- Parsing the LD19's 230400-baud packet stream on an ESP32 is the hard part of the
  whole project and is far less beginner-documented than on a Pi.
- **No on-robot data logging** — you record runs on video only, or stream
  telemetry over Wi-Fi to the laptop.
- Harder to debug (no screen, no shell).

| Change vs. recommended | Δ price |
|---|--:|
| Remove Raspberry Pi 4 2 GB | −$55 |
| Remove microSD card | −$8 |
| Remove USB power bank | −$12 |
| Add [ESP32 DevKitC board](https://www.amazon.com/s?k=ESP32+DevKitC+38+pin) | +$7 |
| Add [MP1584 / LM2596 buck converter](https://www.amazon.com/s?k=lm2596+buck+converter+module) (7.4 V → 5 V for the ESP32) | +$3 |
| **New delivered total** | **~$185** |

Only take Path B if the budget genuinely can't reach ~$276. The Pi version is
much more likely to finish on schedule.

---

## 3D-printed parts (≈ $4 of filament)

Seven printed parts mount the sensors and Pi — generated and fit-checked in
[`../hardware/`](../hardware/) (`python hardware/generate.py` then
`python hardware/verify_fit.py`, 37/37). ~174 g of PLA/PETG, so ~$3–4 of filament
on the printer you already have. STLs: `deck`, `lidar_mast`, `sonar_turret_base`,
`sonar_turret_rotor`, `sonar_encoder_gantry`, `battery_clip`, `imu_bracket`.

## What you also need but probably already own (─ $0)

- The **laptop** — flashes the SD card, connects to the robot over SSH, runs
  `analysis/analyze.py`, **and trains the localisation network** (`sim/rl/`,
  PyTorch CPU, ~35–50 min per sensor; the driving is classical code — see
  `docs/iteration-history.md`). **No GPU, no cloud, no extra spend** — it adds
  nothing to the bill of materials; the robot is unchanged.
- A **phone + tripod / high shelf** overlooking the whole course for the run video.
- A **ruler or tape measure** placed in the camera frame as a scale reference.
- **Painter's tape** (a lot — the course outline is 20 × 12 ft) + a permanent marker.

### The course — buy or borrow (see `docs/course.md`)

- **~240 sq ft of flat indoor floor**, 20 × 12 ft clear (gym, hallway, garage,
  cleared room). This is the biggest logistical ask of the project — line it up
  before ordering parts.
- **14 identical traffic cones**, 18 in tall / ~10 in base. Real 18 in PVC cones
  run **$4–7 each** ($55–100 for 14); 9 in cones or even 14 matched plastic cups
  weighted with a coin also work if the floor space is tight — keep them
  **identical**. Log the spend either way.
- A **lux meter** — a free phone light-meter app is acceptable; note which one.
- A **multimeter** or the batteries' own voltage readout to check the 7.2–8.0 V
  band.
- A **kitchen scale** to match robot mass across the two sensor builds.

---

## Buying order (do this first)

1. **LiDAR** — longest lead time. Order the day you start.
2. **Raspberry Pi + microSD** — so you can set up the OS while other parts ship.
3. **Chassis kit + L298N + power** — the mechanical build.
4. **HC-SR04 3-pack + FS90R servo + AS5600 + slip ring + wiring kit + standoffs/zip ties** — one Amazon
   order.

Keep every receipt in `docs/` (a `receipts/` folder) so the running spend log
below reflects actual cost against the $300 budget.

## Running spend log

Fill this in with **actual** prices as orders arrive:

| Date | Item | Vendor | Actual $ (incl. tax/ship) | Running total |
|---|---|---|--:|--:|
| | | | | |
| | | | | |

Target ceiling: **$300.00**
