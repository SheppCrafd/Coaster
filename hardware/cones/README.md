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
taper is fine. Keep the base flat and weighted enough not to tip in a light
draught.

## Files

Drop the STL(s) straight in this directory:

- `cone.stl` — the single cone design (print × 14), **or**
- `cone_body.stl` + `cone_base.stl` etc. if the design is multi-part.

A cone is ~457 mm tall, so it will not fit a 250 mm printer bed upright — expect
to print it in sections, sliced at a height that bridges cleanly, or scale the
model to your bed and note the true size you built to in `docs/course.md`.
