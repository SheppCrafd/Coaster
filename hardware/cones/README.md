# Cones — user-supplied STLs

The 14 course cones are **your** design. This directory is where their STL files
live once you deliver them; nothing here is generated or fit-checked by the
`hardware/` scripts — cones are free-standing course props, not robot parts.

## Dimensions the cones must hit

From [`../../docs/course.md`](../../docs/course.md) — that file is the spec of
record:

- **Base diameter:** 10 in / **254 mm**
- **Height:** 18 in / **457 mm** (0.4572 m)
- All **14 identical**, one colour. Cone type is a fixed property of the course,
  so the only hard requirement is that every cone matches every other cone.

The simulator models each cone as a circle of the base diameter; the physical
shape above the base is not a controlled variable, so a standard traffic-cone
taper is fine.

## Filament-conservative — required

14 cones at 457 mm tall is the biggest print on the project; a solid or
high-infill design would be ~kg of plastic. Design them lean:

- **Hollow shell**, 2 perimeters (or vase / spiralize mode), **0 % infill**.
- **No solid base slab** — an open base, or a thin cross-rib, or a shallow tray.
- **Stability by ballast, not by plastic**: a pocket or lip in the base to drop
  in washers / sand / a bolt so the cone doesn't tip in a draught. Add the same
  ballast to every cone so they stay identical in mass as well as shape.
- Budget: **≤ ~50 g of filament per cone** (≤ ~700 g for all 14).

## Files

Drop the STL(s) straight in this directory:

- `cone.stl` — the single cone design (print × 14), **or**
- `cone_body.stl` + `cone_base.stl` etc. if the design is multi-part.

A cone is ~457 mm tall, so it will not fit a 250 mm printer bed upright — expect
to print it in sections, sliced at a height that bridges cleanly, or scale the
model to your bed and note the true size you built to in `docs/course.md`.
