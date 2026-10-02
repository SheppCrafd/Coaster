# Course cones

The 14 course cones are printed from `hardware/stl/cone.stl`, which
`hardware/build_stl.py` renders from `cone()` in `hardware/cad/sensorbot.scad`.
They are course props, not robot parts, so `verify_fit.py` doesn't
collision-check them, but they pass the same watertight, single-body and
bed-fit checks as every printed part, and it checks their size against
`hardware/params.py`.

## Specification

The course specification is [`docs/course.md`](../../docs/course.md).

- **101.6 mm (4 in) across at the base, 30 mm across at the open top,
  228.6 mm (9 in) tall.**
- All 14 identical and one colour.
- A plain taper with no flange wider than the base.

The taper matters: the simulator models each cone as this exact frustum, so the
sensors see the cone's width at their own height (about 72 mm at 95 mm).
`hardware/verify_fit.py` checks that the simulator's taper matches `params.py`.
Changing any cone dimension means changing it in `sensorbot.scad` and
`params.py`, regenerating the course map
(`python sim/render_course_map.py --hero --out docs/course_map.png`), and
re-running the simulator.

## Printing

- A hollow shell with 0.6 mm walls and six internal ribs; the outside stays a
  clean frustum. Print with **0% infill**.
- A solid 0.6 mm floor; open at the top.
- About 45 g of PLA per cone (`hardware/FIT_REPORT.md` lists the modelled mass).
- Ballast each cone after printing (washers or sand in the hollow interior) so it
  doesn't tip, using the same amount in every cone.

```bash
python hardware/build_stl.py    # writes hardware/stl/cone.stl with the other parts
```
