# Bill of Materials

**Goal: everything (robot + sensors + supplies) under $300 delivered.**

Prices are US, mid-2026, and *will* drift — treat them as estimates and re-check
before ordering. Add ~8–10% sales tax on US orders and check each store's
shipping.

---

## Recommended cart — "safe under $300" (~$260 delivered)

Raspberry Pi as the brain. It reads the LiDAR over USB, reads the ultrasonic over
GPIO, drives the motors, **and logs every run to CSV on the robot** — which makes
data collection far less error-prone.

| # | Item | Qty | Purpose | Est. price | Where |
|--:|---|--:|---|--:|---|
| 1 | **LDROBOT LD19 / D300** 360° DTOF LiDAR (incl. USB-UART adapter board) | 1 | The LiDAR condition | **$99** | AliExpress (LDROBOT/youyeetoo store). ~2–4 wk shipping — **order first**. US alt: Waveshare / OZRobotics / Newegg ~$110–115 |
| 2 | **Raspberry Pi 4 Model B, 2 GB** | 1 | Robot brain (2 GB is plenty — no ROS, no vision) | **$55** | PiShop.us, CanaKit, Adafruit, Vilros |
| 3 | microSD card 32 GB, A1/C10 (SanDisk/Samsung) | 1 | Pi OS | **$8** | Amazon / any |
| 4 | 4WD robot car chassis kit — acrylic plate, 4× TT gear motors, 4 wheels, hardware, 18650×2 battery holder | 1 | Rolling platform | **$18** | Amazon ("4WD smart robot car chassis kit TT motor") |
| 5 | L298N dual H-bridge motor driver board | 1 | Pi GPIO → motor power | **$5** | Amazon / AliExpress |
| 6 | HC-SR04 ultrasonic sensor (3-pack) | 1 | The ultrasonic condition (1 used on servo; spares / optional fixed array) | **$8** | Amazon |
| 7 | SG90 micro servo (9 g) | 1 | Sweeps the HC-SR04 so it produces an angular scan like the LiDAR | **$4** | Amazon (often 4-pack ~$12 — 1 is enough) |
| 8 | USB power bank, 5000 mAh, ≥2.4 A output, + short USB-C cable | 1 | Powers the Pi (separate from motors) | **$12** | Amazon |
| 9 | 2× 18650 Li-ion cells (button-top, e.g. 3000 mAh) | 1 pr | Motor power (into the kit's holder → L298N) | **$6** | Amazon |
| 10 | 18650 charger (2-bay) | 1 | Recharge between run blocks | **$9** | Amazon |
| 11 | Jumper wires (M-M, M-F, F-F), mini breadboard, 1 kΩ + 2 kΩ resistors | 1 kit | Wiring; resistor divider on HC-SR04 ECHO (5 V → 3.3 V) | **$10** | Amazon starter kit |
| 12 | Zip ties, double-sided foam tape, spare M3 nylon standoffs | 1 | Mounting the Pi, LiDAR, servo, breadboard | **$6** | Amazon / hardware store |
| | **Parts subtotal** | | | **~$240** | |
| | Est. tax + shipping on US items | | | **~$20** | |
| | **Delivered total** | | | **~$260** | leaves ~$40 for one dead part |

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
| Add ESP32 DevKitC board | +$7 |
| Add MP1584 / LM2596 buck converter (7.4 V → 5 V for the ESP32) | +$3 |
| **New delivered total** | **~$185** |

Only take Path B if the budget genuinely can't reach ~$260. The Pi version is
much more likely to finish on schedule.

---

## What you also need but probably already own (─ $0)

- The **laptop** (Miryam) — used only to flash the SD card, SSH into the robot,
  and run `analysis/analyze.py`. No GPU needed.
- A **phone + any tripod / stack of books** for the overhead run video.
- A **ruler or tape measure** placed in the camera frame as a scale reference.
- **Painter's tape** for the arena and obstacle marks.
- **Obstacles** (see `docs/procedure.md`): cardboard box, empty plastic bottle,
  foam block or firm pillow, a rigid board (clipboard / cutting board), a 15 mm
  dowel or a chair leg.
- A **lux meter** — a free phone light-meter app is acceptable; note which one.
- A **multimeter** or the batteries' own voltage readout to check the 7.2–8.0 V
  band.
- A **kitchen scale** to match robot mass across the two sensor builds.

---

## Buying order (do this in Week 1)

1. **LiDAR** — longest lead time. Order the day you start.
2. **Raspberry Pi + microSD** — so you can set up the OS while other parts ship.
3. **Chassis kit + L298N + power** — the mechanical build.
4. **HC-SR04 3-pack + SG90 servo + wiring kit + standoffs/zip ties** — one Amazon
   order.

Keep every receipt in `docs/` (a `receipts/` folder) — a real project logs its
actual spend, and the fair may ask.

## Running spend log

Fill this in with **actual** prices as orders arrive:

| Date | Item | Vendor | Actual $ (incl. tax/ship) | Running total |
|---|---|---|--:|--:|
| | | | | |
| | | | | |

Target ceiling: **$300.00**
