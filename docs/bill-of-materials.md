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

| # | Item | Qty | Purpose | Est. price |
|--:|---|--:|---|--:|
| 1 | **LDROBOT LD19 / D300** 360° DTOF LiDAR (incl. USB-UART adapter board) | 1 | The LiDAR condition | **$99** |
| 2 | **Raspberry Pi 4 Model B, 2 GB** | 1 | Robot brain (2 GB is plenty — no ROS, no vision) | **$55** |
| 3 | microSD card 32 GB, A1/C10 (SanDisk/Samsung) | 1 | Pi OS | **$8** |
| 4 | 4WD robot car chassis kit — acrylic plate, 4× TT gear motors, 4 wheels, hardware, 18650×2 battery holder | 1 | Rolling platform | **$18** |
| 5 | L298N dual H-bridge motor driver board | 1 | Pi GPIO → motor power | **$5** |
| 6 | HC-SR04 ultrasonic sensor (3-pack) | 1 | The ultrasonic condition (1 used on servo; spares / optional fixed array) | **$8** |
| 7 | SG90 micro servo (9 g) | 1 | Sweeps the HC-SR04 so it produces an angular scan like the LiDAR | **$4** |
| 8 | USB power bank, 5000 mAh, ≥2.4 A output, + short USB-C cable | 1 | Powers the Pi (separate from motors) | **$12** |
| 9 | 2× 18650 Li-ion cells (protected button-top, ~3000 mAh) | 1 pr | Motor power (into the kit's holder → L298N) | **$6** |
| 10 | 18650 charger (2-bay smart charger) | 1 | Recharge between run blocks | **$9** |
| 11 | Jumper wires (M-M, M-F, F-F), mini breadboard, resistor assortment (need 1 kΩ + 2 kΩ) | 1 kit | Wiring; resistor divider on HC-SR04 ECHO (5 V → 3.3 V) | **$10** |
| 12 | Zip ties, double-sided foam tape, spare M3 nylon standoffs | 1 | Mounting the Pi, LiDAR, servo, breadboard | **$6** |
| | **Parts subtotal** | | | **~$240** |
| | Est. tax + shipping on US items | | | **~$20** |
| | **Delivered total** | | | **~$260** — leaves ~$40 for one dead part |

### Buy links

Prices/stock drift — check before ordering. Where a row lists several, the first
is the suggested buy.

1. **LD19 / D300 LiDAR** —
   [AliExpress, LDROBOT store ~$99](https://www.aliexpress.com/item/1005003012681021.html) (2–4 wk ship, **order first**, usually no US sales tax) ·
   [Waveshare DTOF LIDAR LD19](https://www.waveshare.com/dtof-lidar-ld19.htm) ·
   [Amazon — youyeetoo FHL-LD19](https://www.amazon.com/youyeetoo-D300-Resistant-Raspberry-Tutorial/dp/B0B1QCV4XR) ·
   [OZRobotics LD19 D300 kit](https://ozrobotics.com/shop/ld19-d300-lidar-developer-kit-360-dtof-laser-scanner-support-ros1-ros2-raspberry-pi-jetson-nano/) ·
   [Newegg ~$115](https://www.newegg.com/p/1W7-00T2-022S4).
   Substitute: [RPLIDAR C1](https://www.slamtec.com/en/C1) if you find it cheaper.
2. **Raspberry Pi 4 Model B 2 GB** —
   [PiShop.us](https://www.pishop.us/product/raspberry-pi-4-model-b-2gb/) ·
   [CanaKit](https://www.canakit.com/raspberry-pi-4-2gb.html) ·
   [Adafruit #4292](https://www.adafruit.com/product/4292) ·
   [Amazon](https://www.amazon.com/Raspberry-Pi-Model-2GB/dp/B09TTNPB4J) ·
   [Vilros](https://vilros.com/products/raspberry-pi-4-model-b-1).
3. **microSD 32 GB** —
   [Amazon: "SanDisk 32GB Ultra microSDHC A1"](https://www.amazon.com/s?k=sandisk+32gb+ultra+microsdhc+a1).
4. **4WD chassis kit** —
   [Amazon B0DSBQNCGG](https://www.amazon.com/Robot-Chassis-Smart-Arduino-Raspberry/dp/B0DSBQNCGG) ·
   [Amazon B07F759T89 (long-running kit)](https://www.amazon.com/Robot-Chassis-Motor-Arduino-Raspberry/dp/B07F759T89) ·
   [with speed encoders, B0DBGMNNZX](https://www.amazon.com/Robot-Smart-Chassis-Encoder-Education/dp/B0DBGMNNZX) (encoders are a nice-to-have, not required).
5. **L298N motor driver** —
   [Amazon 2-pack B07PFC4RRB](https://www.amazon.com/Controller-Stepper-Arduino-Electric-Projects/dp/B07PFC4RRB) ·
   [search](https://www.amazon.com/s?k=L298N+motor+driver+module).
6. **HC-SR04 ultrasonic** —
   [SparkFun SEN-15569 (single, 5 V)](https://www.sparkfun.com/products/15569) ·
   [Amazon 3–5 packs](https://www.amazon.com/s?k=HC-SR04+ultrasonic+sensor+5+pack).
7. **SG90 micro servo** —
   [PiShop SG90](https://www.pishop.us/product/sg90-180-degrees-9g-micro-servo-motor-tower-pro/) ·
   [Adafruit #169 (TowerPro SG92R equivalent)](https://www.adafruit.com/product/169) ·
   [Amazon 3-pack](https://www.amazon.com/s?k=SG90+micro+servo+3+pack).
8. **USB power bank (5000 mAh, ≥2.4 A)** —
   [Amazon: "10000mAh slim power bank USB-C"](https://www.amazon.com/s?k=10000mAh+slim+power+bank+usb+c) (10000 is fine too, more runtime).
9. **18650 cells (protected, button-top)** —
   [Amazon: "18650 protected button top 3000mAh 2 pack"](https://www.amazon.com/s?k=18650+protected+button+top+3000mah+2+pack).
   ⚠ Buy from a seller with reviews; counterfeits are common (see `safety.md`).
10. **18650 charger (2-bay)** —
    [Amazon B09PL3PFMP](https://www.amazon.com/Battery-Universal-Rechargeable-Batteries-Compatible/dp/B09PL3PFMP) ·
    [XTAR official store](https://www.amazon.com/stores/XTARUSOfficial/page/0A3642B2-ADA4-42EA-8EAF-2A2A1FF393B1).
11. **Jumper wire + breadboard + resistor kit** —
    [Amazon: "breadboard jumper wires resistor kit"](https://www.amazon.com/s?k=breadboard+jumper+wires+resistor+kit).
    (A 1 kΩ + 2 kΩ pair makes the ECHO divider; any ~1:2 ratio in the 1–20 kΩ range works.)
12. **Standoffs / zip ties / tape** —
    [Amazon: "M2 M2.5 M3 nylon standoff kit"](https://www.amazon.com/s?k=m3+nylon+standoff+assortment+kit) · zip ties + foam tape from any hardware store.

Reference datasheets (for the write-up, not for buying):
[LD19 product page + manual (Waveshare)](https://www.waveshare.com/wiki/DTOF_LIDAR_LD19) ·
[HC-SR04 hookup (SparkFun)](https://learn.sparkfun.com/tutorials/hc-sr04-ultrasonic-sensor-hookup-guide).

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

Only take Path B if the budget genuinely can't reach ~$260. The Pi version is
much more likely to finish on schedule.

---

## 3D-printed parts (≈ $3 of filament)

Five printed parts mount the sensors and Pi — generated + fit-checked in
[`../hardware/`](../hardware/) (`python hardware/generate.py` then
`python hardware/verify_fit.py`). ~130 g of PLA/PETG total, so ~$2–3 of filament
on the printer you already have. STLs: `deck`, `lidar_mast`, `servo_cradle`,
`ultrasonic_head`, `battery_clip`.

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
