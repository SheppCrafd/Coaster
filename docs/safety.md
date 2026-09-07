# Safety

Keep a copy of this on the project board — judges look for it.

> Reviewed 2026-09-06 — no changes. The hybrid-controller update (net + classical
> navigator, full history in `docs/ITERATION_HISTORY.md`) and the added MPU-6050
> IMU / wheel encoders don't affect anything here: same Class 1 laser, same
> battery, same speed cap, same moving-robot handling.

## Laser (LD19 / D300 LiDAR)

- The LD19 is a **Class 1 laser product** (905 nm infrared, pulsed). Class 1 means
  it is **eye-safe under all normal conditions of use** — no goggles required.
- Still: don't disassemble the module, don't stare into the aperture from a few cm
  away, and don't run it with the housing open. The spinning is what keeps any
  single spot's exposure tiny.
- Infrared is invisible — you can't tell by looking whether it's on. Treat it as
  "on" whenever powered.

## Batteries (18650 Li-ion)

- Use **button-top protected cells** and a proper **Li-ion charger**. Never charge
  Li-ion on a NiMH charger.
- Never short the terminals (loose cells in a pocket with keys = fire). Store in a
  case.
- Don't over-discharge: stop using a pack at **~6.4 V** (3.2 V/cell) even if the
  robot still moves.
- Charge on a hard, non-flammable surface, not unattended overnight.
- If a cell gets hot, puffs, or smells sweet/chemical: stop, move it outdoors
  away from anything flammable, don't inhale the fumes.
- Tape a small **kill switch** in the battery positive lead; use it to stop the
  robot rather than grabbing at moving wheels.

## Moving robot

- Clear the floor of feet, pets, and cables before a run. It's slow (~0.25 m/s)
  but it will drive into an ankle.
- Test near the ground, not on a table edge.
- Fingers away from the wheels/gears when powered.

## Workshop

- Soldering (if any): ventilated area, stand, don't breathe the flux smoke, wash
  hands after handling solder.
- Small parts (M3 hardware, jumper ends): keep away from young siblings/pets.

## Data-collection sessions

- Sessions are long and repetitive — take breaks so scoring attention stays sharp.
- Two people during filming: one runs the robot, one watches the far side / kill
  switch.
