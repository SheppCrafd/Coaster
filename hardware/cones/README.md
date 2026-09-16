# Cones — generated STLs

The 14 course cones are built by `hardware/generate.py` (`cone.stl`, print × 14)
— not user-supplied. Free-standing course props, not robot parts, so
`verify_fit.py` doesn't sweep/collision-check them against anything, but they
still get the same watertight/single-body/bed-fit treatment as every other
part in the export loop.

## Dimensions the cones must hit

From [`../../docs/course.md`](../../docs/course.md) — that file is the spec of
record:

- **Base diameter:** 4 in / **101.6 mm** (< the 5 in / 127 mm limit)
- **Height:** 9 in / **228.6 mm** (< the 240 mm limit)
- All **14 identical**, one colour. Cone type is a fixed property of the course,
  so the only hard requirement is that every cone matches every other cone.

Shrunk 2026-09-11 from an earlier 10in/18in design specifically so a cone
prints **in one piece** on a 250 mm bed (228.6 mm tall clears it with 21 mm to
spare) instead of needing sectioned prints. Both the old and new sizes are
inside the sim's trained cone-size domain-randomization range
(`sim/course_generator.py` `CONE_SIZE_RANGE_M`: 19–152 mm radius, 76–610 mm
height), so shrinking the frozen hero-course cone size didn't need a retrain
— see [[2wd-retrain-random-gap-finding]] / `docs/algorithm.md` for the training
history this sits on top of.

The simulator models each cone as a circle of the base diameter; the physical
shape above the base is not a controlled variable, so a standard tapered
traffic-cone shape (open top, no flared flange wider than the base) is used.

## Filament-conservative — required

- **Hollow shell**, ~0.8 mm wall (≈ 2 perimeters at a 0.4 mm nozzle), **0 %
  infill**.
- **Solid floor only** (≈1.2 mm) — no solid body, no cap at the top (open).
- **Stability by ballast, not by plastic**: the open hollow interior doubles
  as the ballast pocket — drop in washers / sand / a bolt after printing so
  the cone doesn't tip in a draught. Same ballast in every cone keeps mass
  identical too, not just shape.
- Budget: **≤ ~50 g of filament per cone** (≤ ~700 g for all 14) — `generate.py`
  prints the modelled volume so you can check this before committing to 14
  prints; `hardware/params.py` `CONE_*` constants are the single source of
  truth if you need to retune wall thickness or taper.

## Regenerating

```bash
python hardware/generate.py     # writes hardware/stl/cone.stl among the rest
```

If you ever change `docs/course.md`'s cone dimensions again, update
`hardware/params.py`'s `CONE_BASE_D` / `CONE_TOP_D` / `CONE_HEIGHT` to match —
and re-freeze the hero course at the new size with
`python sim/render_course_map.py --hero --out docs/course_map.png` (it'll also
print the new `CONES_XY` to paste into `src/robot/course.py` **and**
`src/robot/obs_spec.py` — both copies must match, `check_obs_parity.py` will
fail loudly if they don't).
