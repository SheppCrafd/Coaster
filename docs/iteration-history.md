# Iteration history

Every approach tried for the robot's controller and simulator, in order, with the
result and whether it survived into the current design. The session tables come
first; the detailed chronology of the learned-controller work follows them.

**Summary.** Sessions 1 and 2 tried to learn navigation end to end with
reinforcement learning and behaviour cloning; no version exceeded about 5% on the
real evaluation. Session 3 reached the target with a hybrid: classical planning on
a pose estimate held accurate by a continuous scan match, plus a small network
that resolved only the room's 180° front/back ambiguity. Session 4 removed that
network: including the known cone layout in the startup scan match resolves the
ambiguity directly. Session 5 fixed a perception bug and several printed-part
defects. Session 6 audited the simulator against the physical robot and corrected
every mismatch it found. There is no learned component in the current pipeline;
current results are in [`simulation.md`](simulation.md#results).

Figures quoted in Sessions 1–5 were measured with the simulator as it stood at the
time, before the Session 6 corrections, and are kept as a record rather than as
current results. Several tools named there (`check_obs_parity.py`,
`check_nav_parity.py`, `check_reward.py`, the ONNX export) were removed with the
network in Session 4.

The target throughout was a controller that clears at least 83–87% of runs for
both sensors, under the real placement protocol, with the simulated robot matching
the physical one exactly (the "real-to-sim gap", RTSG, held at zero) and an
identical method for both sensors.

---

## Session 1 — end-to-end PPO; blind self-localisation is the wall

Goal: one recurrent PPO policy per sensor that drives end-to-end from the beam,
the onboard odometry, and the known map.

| Run(s) | What changed | Result | Verdict |
|---|---|---|---|
| R1–R4 | Reward rework: non-farmable shaping, spawn-band curriculum, solid perimeter walls; 4M-step pairs | Collapse or apparent hang near 490k steps every time; clear-rate fades as the curriculum approaches full difficulty | Recipe kept; navigation not learned |
| R5–R14 | Observation redesign (binned range scan + odometry anchor), GRU 256→384, heading-weight sweeps, live dashboard | In-training success peaks at 20–25% mid-curriculum, always fading to 1–8% at full difficulty | The in-training figure is curriculum-ramp noise, not the real number |
| R15–R17 | Two-phase schedule: a localisation pre-train, then full PPO; position / heading / sign auxiliary losses | Position error converges to ~0.15–0.22; **heading error never drops below ~0.50 (LiDAR) / ~0.67 (ultrasonic)** | Position is learnable; absolute heading is not |
| R18, R18b–g | Landmark cross-attention (scan tokens query the cone/goal/wall map), multi-head; entropy and curriculum-speed sweeps | Six-plus architectures, heading stuck in the same band every time | **Structural finding:** blind global heading self-localisation from one throttled beam sample per step, in a near-rectangular room, is an information problem, not a tuning one |
| R21 | Learned per-token wall/cone classifier (privileged label, non-privileged computation, kept in the export) plus a front/back sign head | Evaluation 0.0–0.7%; the deterministic policy *freezes* on `hero` | The freeze is a real secondary bug → R22 |
| R22 | Entropy anneal fixed so the schedule actually drives the action spread down | Freeze gone, policy commits — but clear-rate still 0–1.7% (it commits to the wrong heading) | Confirms the deterministic mean policy, not sampling noise, is what fails |
| R23 | Feed the auxiliary pose/heading estimate back into the policy latent within the same timestep; it now reads only the observation, so it is part of the exported graph | Evaluation 0.0–0.3% — an explicit wrong heading is no better than an implicit one | RTSG rule clarified: the `loc` head is an *exported, non-privileged component*; only its *training loss target* is privileged. Carried forward. |
| R24 | Deploy-spec change: the operator types the absolute start heading at power-on | First time heading error moved (→ ~0.33 LiDAR) — so heading ambiguity *was* the blocker; but the policy then collapsed to a total freeze (standing still is safe under the reward) | Rejected as a deploy contract — deploy must be fully blind. Reverted in Session 2. |

**Session 1 outcome:** criterion not reached. The finding on record: blind
heading self-localisation is the structural wall.

---

## Session 2 — localisation solved; navigation is the new wall

Deploy is fully blind again. Localisation is solved with an explicit geometric
front end instead of more learned SLAM.

| Change | What | Result | Verdict |
|---|---|---|---|
| `SpinLocalizer` (new, `src/robot/localize.py`) | The robot holds still ~1.6 s while the sensor sweeps; a Monte-Carlo scan-match of the sparse `(bearing, range)` stream against the known room and 14 cones (coarse grid + two local refines); short returns weighted 3× to break the ~180° flip; confidence = inlier fraction × margin | **LiDAR ~85% of placements resolve to < 5° / < 10 cm; ultrasonic ~84%** after a cone-fan fix (predict range as the minimum over a 9-ray fan, σ 0.26 — the wide HC-SR04 cone reports the nearest surface within ±15°). Training heading error → ~0.42, position error → ~0.08. | **Kept — blind global self-localisation is solved.** Shared sim + robot code, so RTSG stays zero. Not a chassis spin (no encoders → open-loop heading would smear the cloud); the sensor head sweeps on its own. |
| `W_FAR` (R25) | Non-telescoping far-from-goal penalty; breaks the R24 freeze basin | Freeze gone (49% timeout at full difficulty vs 96% freeze); a blind, flailing driver, ~2% cleared | Reward change kept; navigation still not learned |
| Localiser + `W_FAR` (R26) | The policy now knows where the goal is | It **beelines through the cone field** — collision 55%+ | Has "go to the goal", lacks "avoid" |
| Reference-nav dense terms (R27) | `K_FWD` / `K_SPIN` / `K_PROX`, from published DRL navigation work | Brief help (collision 30% early) → 52–62% as spawns spread | — |
| Stronger collision + proximity (R28) | `W_COLLIDE` 10→25, `K_PROX` up | Over-suppressed: collision 24% but the policy *balks*, timeout 55%+ | R25–R28 bracket it: weak penalty → crash, strong → freeze, middle → ~20% |
| Free the final approach (R29–R30) | `W_COLLIDE`→14, a non-telescoping closing pull, proximity penalty gated off in the final approach; entropy and curriculum-speed sweeps | Same ~15–25% plateau | — |
| Egocentric polar goal in the observation (R31) | `goal_dist`, `cos`/`sin` of bearing-to-goal in the body frame; OBS_DIM 235→238 | ~15% and declining through mid-curriculum | The reference-nav ingredient that was missing; did not move the result |
| Final uninterrupted runs (R32–R33) | Entropy 0.02 / 0.035, full curriculum | R33 reached full difficulty at ~3.5% in-training; `hero` 0.7% / `heldout` 0.7% / `random` 4.3% deterministic | — |
| Behaviour-cloning attempt | A privileged A* + pure-pursuit expert (64% clear standalone) plus a recurrent MSE clone | Clone MSE 0.05 → 0.011, **closed loop still 0–5%** — the imitation is on the localiser-seeded observation, not the expert's true pose; ~20% of episodes the flip makes the polar goal point backward; no time to fine-tune | — |

**Session 2 outcome:** criterion still not reached, but end-to-end learned
navigation is now a known-hard sparse-reward problem and is abandoned. Nine PPO
runs plus behaviour cloning; every full-difficulty evaluation ≤ 5%.

---

## Session 3 — the hybrid pipeline — criterion reached

The network does **one** learned thing (the front/back sign). Everything else is
classical, and the pose estimate is kept accurate.

| Change | What | Result | Verdict |
|---|---|---|---|
| IMU + wheel encoders | `src/robot/odometry.py`: MPU-6050 gyro (I²C 0x68) + dual Hall quadrature encoders (BCM 16/20/21/26); heading from measured yaw-rate, position from measured encoder speed. `world2d` gains matching per-episode noise/scale randomisation; `imu_bracket` CAD, `verify_fit` all-pass. | Heading drift ~25° → ~2°, position drift ~0.7 m → ~0.1–0.4 m over an 18 s run | **Kept.** Replaces the open-loop command-model dead-reckon. |
| Odometry noise model → datasheet | `gyro_bias` σ 0.0020→0.0010, `gyro_noise` 0.005→0.0035, `enc_scale` ±1.5%→±0.8%, `enc_noise` 0.004→0.003 | Halves the between-refine drift | **Kept**, flagged as datasheet-derived pending real measurement (`BUILD.md` §3.2) |
| `Navigator` (new, `src/robot/navigator.py`) | A* on the known 14 cones + a wall-margin band + pure-pursuit + a narrow last-resort beam-reactive guard | **100% on the true pose** (40/40 `hero`); ~37% on the drifted odometry pose | **Kept.** Wall margins of 0.30 / 0.15 m were tried and were worse (they squeezed the corridor and raised collisions); settled at 0.11 m. The beam guard was retuned narrow (30° / 0.26 / 0.13 m) — a wider 55° / 0.40 m co-pilot over-braked on every cone (96% timeout). |
| Goal-region re-localise | A stationary `SpinLocalizer.solve()` partway down the course | **Catastrophic** — a partial sweep matches the wrong room end about three times in four (`odom_err` > 5 m, robot into a wall) | **Removed** (`Navigator.want_relocalize` kept as an inert always-false attribute) |
| `TrackingLocalizer` (new, `src/robot/localize.py`) | Continuous **bounded** local scan-match: every ~14 steps, refine over a ±0.25 m / ±3° box around the running odometry→room correction, against a rolling ~1.6 s beam window, low-pass blended | **Plain hybrid 37% → 100% / 86%** on `hero` / `random` | **Kept — the unlock.** The bounded box cannot reach the flipped room end, so it only ever corrects drift. `apply_T` and `track_step` are shared byte-identically between evaluation and robot. |
| Ultrasonic checkpoint | `bc_pretrain.py --sensor ultrasonic`, identical flags, stopped at round ~120/700 (converged: action MSE 0.01, position error 0.03, heading error 0.10) | Ultrasonic `hero` 100% / `random` 93% | Kept |
| Localisation-health speed governor | `TrackingLocalizer.conf` (rolling scan-match quality) → `speed_cap_from_conf` → `Navigator.action(speed_cap=)` | The strong version (0.55 speed floor) cost ~3% extra timeouts on `random` for no clear-rate gain | **Kept gentle** — retuned so that a normal `conf ≥ 0.55` has no effect; only a real collapse (`conf ≤ 0.35`) eases to a 0.85 floor. A sim no-op (confirmed 100 / 85.6 / 100 / 93.3); a real-hardware safety margin. Monotone-safe; `check_nav_parity` asserts `speed_cap ≤ 1.0`. |
| Network position prior into the tracker | Fold the network's position estimate into the scan-match refine, agreement-gated (only when it agrees within 0.30 m, then at 25% weight) | **85.6% vs 86% on `random`** (180 episodes sharded) — no help | **Reverted** (`_LOC_PRIOR_ON = False`; the plumbing and agreement gate are kept). The network's position estimate is not accurate enough to beat the bounded scan-match. |

### Session 3 tooling (kept)

- **Hybrid viewer** — `sim/rl/view2d.py` / `view_web.py` run the real deploy
  pipeline by default (`rollout.HybridDriver` / `step_frame_hybrid`); `--raw`
  shows the ignored net-drives path. Watch the robot localise and thread the
  cones with no hardware.
- **`sim/rl/check_nav_parity.py`** — replays one fixed `(odom, loc, beam)`
  sequence through the shared pipeline twice and asserts byte-identical `(v, w)`,
  tracker transform, and bounded governor.
- **`sim/rl/eval.py --seed0`** — shard a large evaluation across cores (N copies,
  staggered seed, sum the counts).

---

## Session 4 — the network retired entirely; known-map classical localization

The experiment's question changed: instead of "how well did I build and train
a robot," the sim bar became **100% for both sensors, no less** (a
deterministic planner against a correctly-classified obstacle set should get
there — a stochastic learned component has no business being the reason it
doesn't), with the real science moved to a later phase: apply real-world
effects the classifier's geometric assumptions never accounted for (fog,
dangling strings, an odd-shaped obstacle, etc. — see `experiment-design.md`)
and compare how much each sensor's performance degrades. That reframing is
what made removing the network possible to justify: its one job (the 180°
sign) needs to be done some other way, cleanly, or the whole redesign doesn't
happen.

| Change | What | Result | Verdict |
|---|---|---|---|
| Perception module (new, `src/robot/perception.py`) | Cluster contiguous angular returns; fit each cluster to a line and a circle; classify wall vs. cone from the fit + the known physical cone diameter (a build constant, not a position) | Correctly separates wall from cone on synthetic scans, including clusters that straddle the 0°/360° seam (a real bug in the first cut of the angular-clustering math — fixed: sorting by raw `bearing % 360` doesn't produce a physically correct walk order for a wrapping cluster; fixed by cutting the circle at its single largest gap instead of at the arbitrary 0° mark) | **Kept.** |
| Disambiguating test-move (tried, then disproved) | Keep both rival wall-only poses from the startup spin, drive a short locally-verified-clear distance, rescan, and see which hypothesis' predicted wall ranges match reality | **Proved impossible, not just measured.** A rectangle's 180° rotational symmetry is preserved under *any* motion executed in the robot's own body frame: a hypothesis and its 180°-flip predict *identical* ranges after any self-consistent move, to 1e-15 in a direct numerical check, and this follows algebraically from the room's point-reflection symmetry — the ambiguity is a symmetry of the whole rectangle-plus-own-motion group, not just the static scan. A parallel check ruled out a "does this cone reappear in the same spot" cross-consistency test too, for the same underlying reason (any global rigid transform applied consistently to a self-consistent observation set stays self-consistent). | **Rejected outright** — not tunable, not a corner case. This is why the known cone map is used directly instead (below). |
| Known-map scan-match (`localize.py` rewritten) | Restore the cone-raycast term into `SpinLocalizer._predict` (wall-or-cone-whichever-is-nearer per ray, short returns weighted 6×) — the same structure Session 2's pre-hybrid localizer used, now carrying the ENTIRE localization job instead of leaving the residual ~15% sign errors to the network | Resolves start pose (position + 180° sign) directly from the scan match; no learned component anywhere in the loop | **Kept.** This is the actual fix — the network's one job turned out to be replaceable by the very map lookup it was invented to work around. |
| `ConeMap` (new, `src/robot/perception.py`) | Seeded with the full known course layout at t=0 (`w.layout.cones` in sim / `course.CONES_XY` on the robot) so the planner starts with a complete, correct obstacle map; kept live via `perception.classify_scan` on a rolling window during the drive, for anything NOT on the known map | A real bug found by testing: early detections occasionally landed just outside the room rectangle (a wall corner misclassified as a cone-shaped arc at a glancing angle) — fixed by rejecting any seed/merge outside the known room bounds, since a real cone physically cannot be there | **Kept**, bounds-checked. |
| `navigator.py` rebuilt against a live cone list | Occupancy grid rebuilt from `ConeMap.as_list()` instead of the hardcoded `course.CONES_XY` constant, replanned via A* every single control step (the grid is small enough — ~87×52 cells — that this costs nothing) instead of on a fixed interval | Same A* + pure-pursuit + beam-reactive layer, now sourced from a live (not privileged-static) obstacle list | **Kept.** |
| Odom-seeding bug in `sim/rl/eval.py` (found by testing, fixed same session) | The rewritten eval script solved a startup pose but never wrote it back into the sim world's own `w.ox/oy/oyaw` — the per-step loop then read back the world's UN-seeded odom (still near the spawn-frame origin) instead of the resolved pose, corrupting every subsequent pose estimate within ~10 steps | 100% collision/timeout on the first debug run; root-caused via step-by-step pose tracing, not guessed at | **Fixed** — `w.ox, w.oy, w.oyaw = x, y, yaw` immediately after solving, before the drive loop starts. A reminder that "runs without crashing" and "runs correctly" are different bars — this pipeline needed the debug trace to catch it. |
| Goal-hold time | `course.HOLD_S` 0.5 s → 10 s (500 steps at the 50 Hz target) | — | **Changed** to the experiment's hold requirement; not a finding. |
| Strip the network entirely | Deleted `sim/rl/{net,ppo,train,train_view,bc_pretrain,rollout,expert,reactive_expert,export_onnx,trainctl,check_obs_parity,check_reward,dbg_localize,view2d}.py`, all checkpoints, all training logs/results. `view_web.py` was kept and rewritten (below) — it's a generic trace-player, not training-specific | `sim/rl/eval.py` and `src/robot/policy_runner.py` rewritten to call perception → localize → navigator directly, no ONNX session anywhere | **Done.** `src/robot/avoidance.py` (the frozen 3-sector reflex reference controller) untouched — it never used the map or the network. |

**Result, 60-episode eval, hero course, both sensors:** see
[`simulation.md`](simulation.md#results) / `how-it-works.md` for the current
numbers.

---

## Session 5 — chasing 100%: a real `ConeMap` bug, not a viewer bug

A 100-episode LiDAR batch cleared 100% (0 collisions); sonar's
smaller batches kept showing occasional collisions/timeouts. Debugging the
"Range" viewer surfaced a solid, maxed-out-radius red disc that had no
business being there, which traced back to a real perception bug rather than
a rendering one.

| Change | What | Result | Verdict |
|---|---|---|---|
| Circle-fit bias spawning phantom cones | A grazing/partial-arc view of a real cone (or a room corner's range discontinuity) biases the Kasa circle fit's centre and radius outward — measured up to ~0.8 m off true centre, well past `ConeMap`'s 0.22 m merge radius. Left uncorrected, this spawned a brand-new, maxed-out-radius (0.17 m vs. a real cone's 0.051 m) phantom entry next to the real, already-locked cone instead of just adding a hit to it — sonar's wider beam hits this far more often than lidar's narrow one | Rendered as a solid, fully-opaque blob in the viewer; a spurious extra obstacle the planner had to detour around for nothing | **Fixed** — `ConeMap.seed()` now snaps any live "cone" detection to its nearest already-known/locked entry (within a generous 1.0 m cap) instead of ever spawning a duplicate. Known cones are never closer than ~0.6 m apart on the hero course, so nearest-neighbour snapping is unambiguous. |
| Wall-corner misclassification | Some of the remaining phantoms sat right at a wall, not near any real cone — a wall corner's return can still fool the shape test. A real cone's centre is always `cone_wall_margin_m` (0.3, `course_generator.py`) + its own radius from any wall, so no legal cone can ever be that close | — | **Fixed** — `ConeMap.seed()` rejects any live (non-`known`) candidate within 0.3 m of a wall outright, checked before any merge so a string of near-wall noise can't walk an *existing* entry's averaged position into the exclusion zone one merge at a time either. Deliberately kept at the universal-safe 0.3 m bound (not tightened further) — going higher risks rejecting a real small-radius cone near a wall on a random/heldout course, which is a missed obstacle, not just clutter. |
| Confidence-ramp opacity looked broken | Every hero-course cone is seeded `known=True` with `hits` starting at `confirm_hits` (3) immediately — already ~80% opaque from frame 0, so there was nothing left to visibly "ramp." | `ConeMap.as_list_with_hits()` now also returns each entry's `locked` flag | **Fixed** — the viewer renders a `locked` (known/trusted) cone at full confidence immediately (it has nothing left to prove) and reserves the fade-in ramp for live-only candidates. |
| Diagnostic cloud showing the same wrong color | `ConeMap`'s fixes above stopped bad detections from being *trusted*, but `view_web.py`'s raw per-beam diagnostic cloud still showed `classify_scan`'s original, unfiltered label for the same points | — | **Fixed** — the cloud applies the same known-map sanity check before coloring a point "cone," downgrading an implausible call to "unknown" rather than asserting a color it can't back up. |
| Sonar turret rotor: transducers faced the counterweight | The HC-SR04's two transducer cans were positioned innermost (radius `R+3`, toward the hub) and its PCB/header outermost (`R+7`/`R+9`, toward the tip) — backwards, since a real board's transducers always face opposite its header | Confirmed by inspecting the bore geometry: the tunnel's material intersection put the can's sensing face toward the hub, not the room | **Fixed** in `hardware/generate.py`'s `build_sonar_turret_rotor()` — swapped the offsets so the cans are outermost and the PCB/header innermost. Regenerated STLs; `verify_fit.py` still 56/56. |
| Sonar turret rotor: no way to physically insert the sensor | Fixing the orientation above didn't fix a second, more basic problem: the sensor head was fully sealed. The HC-SR04's cavity (a 46.6 x 21.6 mm PCB pocket, a 6x16x11 mm header pocket, two round transducer bores) had no opening large enough to pass the 45x20 mm board through after printing — only the two 16.8 mm round transducer holes at the tip, way too small | Confirmed by direct ray-cast (not just eyeballing a render): every sample column across the board's full footprint hit solid material before reaching open air | **Fixed** — split the head at the transducer bore's own centreline (`arm_z`) into an open-topped cradle (stays part of `sonar_turret_rotor`) and a new `sonar_rotor_cap` part that closes over it after the module and its wires are dropped in from above, retained by 2 alignment pegs + glue/screws. Splitting exactly at the bore's centre means each half only needs a half-cylinder cut (an open channel, not an overhang) and the two halves re-form the full round hole by construction. Re-verified by the same ray-cast: 20/20 sample columns now clear all the way to the pocket floor. `verify_fit.py` 60/60 (4 new checks for the new part). |
| `imu_bracket`'s mount holes missed the real board | Both MPU-6050 mounting holes were cut at `Y = W/2 - wall/2` (a bracket-wall-derived offset) instead of the datasheet's own `IMU_HOLE_OFFSET_Y` constant, which existed but was never referenced anywhere in `generate.py`. The real board only spans `Y = +-7.8 mm`; the holes landed at `Y = 9.3 mm` — 1.5 mm outside the board's own footprint entirely | Found during a requested sweep of every other part for the same class of assembly-access defect | Three passes, each fixing a real problem the previous one introduced or missed: (1) moved the hole cut to `IMU_HOLE_OFFSET_Y` without moving the ledge material under it -- holes landed over open space, a shallow dimple, not a through-hole; (2) moved the ledges to match, which broke the bracket's closed outer frame; (3) widened the ledges instead of relocating them -- frame closed, holes in material, but that pass ALSO still assumed a diagonal one-hole-per-side layout. **Rebuild #4 (open two-ledge frame, diagonal-hole bug fixed):** `params.py`'s own datasheet comment (`IMU_HOLE_PITCH_Y = 0`) says the real GY-521 pattern is a single row, both holes at the same Y -- the diagonal assumption was wrong from the start. An attempt at replacing the two ledges with one solid top plate fixed the hole-placement bug but, since `IMU_BRACKET_H` happens to equal `2 x IMU_BRACKET_WALL` exactly, a full-footprint plate on a full-footprint foot has ZERO air gap -- it silently became a sealed block, which a render review caught and no automated check did. Reverted to an open two-ledge frame instead. |
| `imu_bracket` restarted from scratch as a simple plate | After 4 patches on the same post-and-ledge framework, the part was restarted with a plainer design: a flat plate, thin walls sized to the real board (not an oversized frame), holes for both the board and the deck, and real room for the wires | Restart for simplicity, not a new defect | **Rebuilt.** A single solid base plate under the board's ENTIRE footprint (so any real hole position is guaranteed to land in material, by construction -- no more matching a rail's position to the hole), with a thin registration rim sized to `IMU_PCB_L x IMU_PCB_W` plus a snug clearance (the board actually fits inside it, not a generic frame). One rim wall is fully open for the header + wire bundle. 2x M2.5 board holes straight through the plate at the real single-row datasheet position; 2x M3 deck-screw holes through two small end tabs beyond the rim (the deck itself is unmodified). `verify_fit.py` 60/60; 2.6 cm^3. |

Net effect at this session's end: lidar independently reconfirmed at 100/100
across two full batches; sonar reconfirmed at 40/40 (0 collisions) after the
`ConeMap` fixes above — a real fix, not sampling noise. Both hardware defects
(rotor assembly access, IMU bracket hole placement) were caught before either
part was printed for real. See `how-it-works.md` for whatever the latest
confirmed numbers are.

### Pre-build hardware + docs sweep (before any part is printed for real)

Following the two IMU and rotor defects, every other part was swept for the same class of bug ("does a real hole actually land
in real material"), verified by ray-casting the actual generated mesh (not
code-reading, not eyeballing a render — both of those already missed real
defects earlier this session).

| Part checked | Found | Fix |
|---|---|---|
| `sonar_turret_base` CR-servo flange holes | Previously flagged, unconfirmed. Ray-cast confirmed solid wall material around both holes; the "empty" centre is the servo's own body pocket, correctly sized. | **No fix needed** — false alarm, closed out. |
| `deck` Pi Zero 2 W standoffs | Fine (an early check used the wrong hole centre — `PI_XY` offset + `PI_YAW` rect-swap — and looked broken; the real position checks out). | None. |
| `lidar_mast` LD19 mount holes (3x) | **Real bug.** The rear cable-routing slot (added in an earlier session to fix a cantilever/overhang defect) was centred at `Y=0` — exactly where the LD19's third (rear-centre) mounting hole also sits — and silently removed all the top-plate material that hole needed. The other two holes worked; this one had nothing to cut into. Confirmed by a render (2 holes visible, not 3) and ray-cast (identical profile with/without the hole). | **Fixed** — slot moved off-centre (`Y=+10mm`), clear of the hole with margin; the matching wall pass-through moved with it so the wire path stays straight. |
| `battery_clip` zip-tie slots | Fine — cut through the wall, floor stays intact underneath. | None. |
| `sonar_encoder_post` AS5600 mount holes | **Real bug.** A support rib (added for the arm's own printability — it has no permanent support underneath, `sonar_encoder_post`'s known print-supports requirement) sits at `Y=+-8`, almost exactly on top of the AS5600 holes at `Y=+-9`. The rib reaches 10mm above the arm's own top surface, but the hole cut only reached 1mm into it — a screw would hit solid rib material after 1mm of travel. Ray-cast showed ~8.5mm of material remaining where a clean hole should show none. | **Fixed** — extended the hole cut through the rib's full height instead of relocating the rib (moving the rib risked a new collision with the spinning rotor below, already verified clear at its current position). |
| GPIO pin map (`motors.py`/`sensors.py`/`odometry.py`) | Fine — 5,6,12,13,18,19 (motors) / 23,24,25 (sensors) / 16,20,21,26 (encoders), all distinct; I2C1 shared correctly (0x68 MPU-6050, 0x36 AS5600); no collision with UART (14/15) or I2C (2/3) pins. | None. |
| `BUILD.md` end-to-end walkthrough | **Real gap, not a code bug.** `docs/bill-of-materials.md` already documents the actual wall plan in full: paper + 4x `wall_corner_bracket` is the primary $0 route (keeps the whole build under $300) *pending a required ultrasonic-reflectivity test*, with coroplast (~$93-128, pushes total to ~$341) as the tested fallback — and it explicitly flags that `course.md`/`experiment-design.md`/`simulation.md`/`procedure.md` all describe coroplast as if it's the only plan. `BUILD.md` never mentioned `wall_corner_bracket` at all, and never listed the validation test — a reader following it literally could build the entire 64 ft wall run without ever checking whether paper even works acoustically for the sonar arm of the experiment. Also stale: part counts said "5"/"6" (now 10, since the rotor cap + this session's parts), and the LiDAR troubleshooting line referenced `/dev/ttyUSB*` (the Zero 2 W has no USB-A; LD19 is wired direct to the UART, `/dev/serial0`). | **Fixed** — added `wall_corner_bracket` to the print list, added a new "1.7b" required test step (tape one paper panel, run `sensors.py --selftest ultrasonic` against it, pass -> paper/$0, fail -> coroplast/~$341), fixed the stale part counts, fixed the LiDAR troubleshooting line. |

---

## Session 6: simulator audit against the physical robot

The parts order changed the robot (a Raspberry Pi 4 in place of the unavailable Pi
Zero 2 W, and TT motors with Hall encoders in place of the chassis kit's optical
discs), which prompted a line-by-line comparison of the simulator with the
physical robot and the written procedure. Every mismatch found was corrected.

| Found | Effect | Fix |
|---|---|---|
| Ultrasonic sensor position: the simulator placed the turret's spin axis 51 mm ahead of the axle with the transducer 55 mm out (randomised 45–57 and 50–60 mm); the CAD puts the axis at 88 mm, on the same mount as the LiDAR, with the transducer 40 mm out | Every earlier ultrasonic result used a sensor 37 mm further back than the real one | Simulator set to 88 mm and 40 mm, randomised by build tolerance; `verify_fit.py` now asserts both against `params.py` |
| Cone shape: cones were straight cylinders of the base radius | The printed cones taper; at the 95 mm sensor height they are 36 mm in radius, not 51 mm | Cones modelled as the printed frustum. The LiDAR sees the radius at its beam's height (including scan-plane tilt); the ultrasonic echo comes from the nearest surface point inside its beam; contact is tested part by part at each part's height |
| Collision outline: still the old 4WD chassis (a 165 mm deck centred on the axle and four wheels at ±75 mm) | The real deck is 185 mm and centred 25 mm ahead of the axle; the ultrasonic head's swept circle was not modelled at all | One outline, `src/robot/footprint.py`, used by the robot and the simulator: deck, two drive wheels, caster, and the ultrasonic head's swept circle when fitted |
| Timeout: 65 s on the robot, 80 s in the simulator | Runs lasting 65–80 s counted as successes in simulation and timeouts in reality | One value, `course.EPISODE_TIMEOUT_S` = 80 s, asserted equal in the simulator |
| Cone size randomised 0.55–1.60× in the placement test, left over from the training curriculum | The real cones are one printed size | Fixed at the printed size |
| Placement: the simulator allowed starts inside the goal disc; the procedure does not | Trivial runs inflated the success rate | Simulator follows the written rule: axle at least 20 cm from every cone, wall, and the goal disc |
| Sensor height and LiDAR tilt were randomised but never applied | Irrelevant with cylindrical cones; with tapered cones the beam height sets the radius the sensor sees | Both applied to the beam |
| Encoders and gyro were continuous in the simulator | The robot reads whole encoder counts and 16-bit gyro steps behind a 44 Hz filter | All three modelled |
| The robot checked out-of-bounds without the heading | The robot tested its outline as if it always faced down the course | Heading passed through |
| No calibration for encoder direction, counts per revolution, or gyro direction | The two mirrored motors count in opposite directions; without a sign correction the robot reads near-zero forward speed | `python -m src.robot.calibrate odometry` added |
| `localize.py` imported `obs_spec` in a way that only worked in the simulator | The robot's deploy loop could not start | Import fixed for both contexts |

The earlier results in this document predate these corrections. The corrected
simulator's results are in [`simulation.md`](simulation.md#results).

---

## What's in the final design (post-Session 4 — no network)

| Component | Learned? | File |
|---|---|---|
| Wall/cone classification | No — geometric line/circle fit | `src/robot/perception.py` `classify_scan` |
| Persistent cone map (known + newly detected) | No | `src/robot/perception.py` `ConeMap` |
| Startup global self-localise, incl. the 180° sign | No — Monte-Carlo scan-match against the known map | `localize.SpinLocalizer` |
| Continuous bounded drift correction | No — local scan-match | `localize.TrackingLocalizer` + `track_step` |
| A* path plan (live cone list) + pure-pursuit + beam guard | No | `src/robot/navigator.py` |
| Localisation-health speed governor (gentle) | No | `localize.speed_cap_from_conf` |
| Onboard odometry (IMU + encoders) | No | `src/robot/odometry.py` |

There is no learned component anywhere in the current pipeline. Session 3's
table above (the network's one job, the front/back sign) is kept as the
historical record of how the criterion was first reached; Session 4 replaced
that one job with the known cone map instead of retraining anything.

## Tried and cut

| Idea | Why it was cut |
|---|---|
| End-to-end learned navigation (9 PPO runs, behaviour cloning, DAgger) | Known-hard sparse-reward obstacle navigation; every full-difficulty evaluation ≤ 5% |
| Operator-supplied start heading | Deploy must be fully blind |
| Goal-region `SpinLocalizer` re-solve | Catastrophic — matched the wrong room end about three times in four |
| Strong localisation-health governor (0.55 floor) | +3% timeouts, no clear-rate gain |
| Network position prior into the tracker | 85.6 vs 86 — the network position estimate is not accurate enough |
| Wide beam-reactive guard (55° / 0.40 m) | Over-braked on every cone — 96% timeout |
| A* grid wall margin 0.30 / 0.15 m | Squeezed the cone corridor and raised collisions on balance |
| The NN sign-classifier (Session 3's one learned job) | Superseded, not disproved — Session 4 found the known cone map does the same job with no training step at all |
| Disambiguating test-move localization (Session 4) | Proved mathematically impossible for a symmetric rectangle under any self-generated motion — see the Session 4 table above |

---

## Detailed chronology

Each step below is stated as **Problem → Change → New problem**. Where a change
was later reverted or made permanent, that is noted inline.

Notation: `R##` is a training run; `Change ##` / `Tweak #` is a code change;
`cur` is curriculum progress 0→1; `SR` / `success` is the in-training rollout
clear-rate (always far above the real evaluation number); `locP` / `locH` are
the auxiliary head's position and heading error.

### Part 0 — project bring-up (pre-RL)

**0.1 — Scaffold.** Nothing existed. Scaffolded the repo — docs, bill of
materials, a 3-obstacle course, and URDF / USD / Webots models. *New problem:* the
first design had several confounded variables.

**0.2 — Single-variable redesign.** Collapsed to **one independent variable —
sensor type**: one chassis, one Pi, one frozen controller, one course, alternated
every run. Field of view was deliberately *not* matched — it is the mechanism
under test. Added fit-verified printable STLs and pre-registered statistics.
**Kept — this is still the experiment's spine.**

**0.3 — Simulator choice + domain randomisation.** Committed to **Gazebo
Harmonic + ROS 2**; built the `lekiwi_sim` package; expanded domain
randomisation to 29 real-hardware factors on a shared physics layer; renamed the
transfer metric from "sim-to-real" to **"real-to-sim gap" (RTSG)** — the sim
matches the robot, not the other way round. **Kept — RTSG-zero is the hard
invariant for the rest of the project.**

**0.4 — Ultrasonic → 360° spinning turret.** A servo-swept ultrasonic is not
architecturally comparable to a 360° LiDAR, so the ultrasonic became a real
**360° spinning turret**: an FS90R continuous servo, an AS5600 magnetic encoder,
and a slip ring, mirroring the LD19. Six printable STLs; `verify_fit` clean.
*New problem:* the FS90R spin-rate constant is still an unmeasured estimate until
the hardware is built.

**0.5 — Reflex controller → trained RL policy.** Replaced the hand-coded
three-comparison reflex with a **recurrent PPO policy** (GRU-128, laptop CPU,
pure PyTorch, ONNX on the Pi) reading the 2-number `(bearing, range)` stream.
**Kept — every later iteration is a modification of this policy.** The reflex
(`src/robot/avoidance.py`) survives only as an out-of-competition baseline.

**0.6 — Adopt the cone course verbatim.** Ported an existing cone-nav task's
course, reward (approach 1.0 / goal 100 / cone-contact −5 / smoothness 0.01),
success/fail rules, and random spawn wholesale. Observation grew 5 → 12 numbers
(odometry added) to keep RTSG minimal.

**0.7 — Trainer 2× faster + a sim-equals-robot fidelity pass.** The first real
4M-step LiDAR run was a limit-cycle failure. Added best-so-far checkpointing, an
LR/entropy anneal, and a difficulty curriculum. The policy's observed pose is now
the **onboard dead-reckoned odometry** (it drifts). The drivetrain applies the
real differential wheel-duty clip. The taped footprint is no longer a wall.
**Kept — odometry-as-observation and the wheel-duty clip are permanent.** *New
problem:* the odometry drift the policy now sees becomes, months later, the thing
it cannot localise against.

**0.8 — Course frozen to the hero layout.** Every training episode is now the
exact hero layout (14 fixed cones, a fixed 3 ft goal disc); the only per-episode
course variation is one uniform cone size, curriculum-ramped. `--course random` /
`heldout` still hit the generator as a generalisation probe the policy never
trains on. **Kept.** *New problem:* the policy has no reason to generalise, so
`--course heldout` is a zero-shot test for the rest of the project.

**0.9 — RTSG driven to zero + persistent map + PPO bug fixes.** Fixed a sonar
time-base desync, replaced optional-wall randomisation with a **sealed 12×20 ft
coroplast arena**, rolled back over-pessimistic sonar glitches, introduced **one
shared `obs_spec.build_obs`** for sim and robot, added a persistent per-episode
obstacle map, and fixed two PPO correctness bugs (a clamped-action log-prob
mismatch, and GRU hidden state leaking across episode boundaries mid-chunk).
**Kept — RTSG-zero, the shared `build_obs`, and the persistent map are
load-bearing for everything after.**

### Part 1 — reward / curriculum ladder

**1.0 — ONNX export crash.** `torch.onnx.export` needed `onnxscript`; a console
encoding error broke the exporter's prints. Fixed with `pip install onnxscript`,
a forced UTF-8 stdout, and `dynamo=True, external_data=False` (one self-contained
`.onnx`). `train.py` now wraps `export()` in try/except so a finished run cannot
be lost to an export error. **Kept.**

**1.1 — Spawn curriculum + non-farmable reward + solid perimeter wall.** The
policy could farm the reward by diving at the goal, ramming a cone, and banking
the approach shaping with no downside; `out_of_bounds` was a centre-point check.
Added a goal-centred spawn band that widens to the full footprint by `cur=1`,
potential-based shaping refunded on any non-success end, and a chassis-rectangle
`out_of_bounds`. **The spawn-band curriculum and the solid wall are permanent;
the refund is not.** *New problem:* `check_reward.py` proved the reward
non-farmable exactly as designed — which removed the learning signal.

**1.2 — Keep shaping on timeout, γ = 1.** With a refund on any non-success end,
stalling for the 30 s clock (return ≈ 0) beat pushing for a rarely-reached goal
(−10 on the way). Changed the refund to collision / wall only; timeout keeps the
banked shaping; shaping made γ = 1 (the γ < 1 form had a "stay alive far away"
farm). **γ = 1 telescoping shaping is permanent.**

**1.3 — Per-step time penalty.** Stalling still paid ~0. Added `W_TIME` so a full
30 s timeout costs more than a clean crash. **`W_TIME` is permanent (value later
0.002).** *New problem:* both sensors then learned near-perfect avoidance but
refused to enter and hold the goal — no dense signal toward the hold, only the
sparse +100.

**1.4 — Stronger time penalty + in-goal ratchet.** Added `W_INGOAL`, a ratchet
paying for every step the hold count reaches a new episode maximum; oscillating
in and out earns nothing. **The ratchet is permanent (value later 0.40).** *New
problem:* a harsher time penalty pushed "commit and crash".

**1.5 — Remove the shaping refund entirely.** Root cause of the repeated
cur ~0.4–0.8 decay: the shaping refund on collision propagates the terminal
penalty spike back onto the approach steps, so the policy learns that approaching
the goal is dangerous. Removed the refund — shaping is always kept, "dive then
crash" nets a bounded, un-repeatable ~+10, and the approach gradient is clean.
**No-refund is permanent.** *New problem, a confound:* the LR/entropy anneal runs
over `total_steps`, so a 300–500k diagnostic anneals exploration to ~55% by full
difficulty while a real 4M run is at ~97% — short runs are strictly harder and do
not predict 4M behaviour.

**1.6 — `W_ENTER` breadcrumb.** Added a one-shot reward the first step the
footprint touches the goal disc. **`W_ENTER` is permanent (value later 12.0).**
*New problem:* the reward-tweak direction is exhausted — six tweaks, five
collapsed 4M runs. Diagnosis: **the goal is not in the observation**; the policy
must dead-reckon to a constant goal position from a drifting odometry estimate,
which is not learnable from a random far spawn with any reward shaping.

### Part 2 — observation rework

**2.1 — Goal vector in the observation.** Added a body-frame offset to the fixed
goal (pure arithmetic on the odometry pose + a constant → RTSG-safe). Superseded
hours later.

**2.2 — Minimal RTSG-safe observation + privileged self-localisation head.**
Stripped the observation to 11 numbers (beam, turn-since-power-on, dead-reckoned
velocity, last command, goal-in-room constant). Added a **privileged
self-localisation auxiliary head** predicting true room-frame `(x, y)` — MSE in
the PPO loss, **training-only, never exported**, so RTSG stays zero. **The
auxiliary head stays for the rest of the project.** *New problem:* over-cut. The
policy collapsed to a total freeze (0% success, 100% timeout, flat for 2.5M
steps).

**2.3 — Accurate robot footprint.** Replaced the placeholder rectangle with five
body-frame rects (deck + four wheels); clearance is the minimum over all five;
`src/robot/course.py` synced. Sim footprint equals robot footprint, asserted.
**Kept.**

**2.4 — Break the freeze basin.** The freeze is a death spiral: flat `W_TIME`
makes "freeze → timeout" safer than "move → maybe crash", and once frozen the
beam sweep stops producing the motion parallax localisation needs. Cut `W_TIME`
to 0.002, added `W_IDLE` per step while nearly stopped and not in the goal,
raised the entropy coefficient. **`W_IDLE` and `W_TIME=0.002` are permanent.**
The policy moved again.

**2.5 — Allow "placed in the goal" training spawns.** The deploy spec requires
parking on spawn if placed in the goal, but validation rejected every spawn near
the goal centre. Training-only layouts now accept a spawn that fails validation
*only* because it overlaps the goal area. **Kept.**

**2.6 — Tighten localisation, force the commit (R9–R10).** Auxiliary head 2 → 4
outputs (adds `cos`/`sin` yaw); raised `W_ENTER` to 12 and `W_INGOAL` to 0.40.
**Those weights are permanent.** *New problem:* same failure — heading error
stuck around 0.70.

**2.7 — Root-cause call (after 10 runs / 13 changes).** This is an information /
capacity problem, not reward shape. The goal-in-room constant carries zero
information unless the GRU already holds a good pose estimate, and the policy
cannot localise from one instantaneous beam sample through a GRU-256 in budget.
Raised hidden size 256 → 384, `curriculum_steps` to 3.0M, `W_APPROACH` to 6.0.
**Hidden = 384 and `W_APPROACH = 6.0` are permanent.** *New problem:* heading
error still stuck ~0.70.

**2.8 — Restore the rolling body-frame beam cloud.** Step 2.2 over-cut the map;
the GRU could not localise from one beam sample. Restored the 24-point body-frame
cloud on the current observation. Also added rolling checkpoints, `--resume`, a
keyboard control panel, and a viewer clean-up. *New problem:* the cloud got
position error to ~0.15 and no further; heading error dead at ~0.70.

**2.9 — Weight the heading auxiliary term 4×.** Split the auxiliary loss into
position and heading. **The split stays; the 4× weight does nothing** — the GRU
cannot infer absolute heading from a body-frame spinning-beam cloud in a
near-rectangle. Confirmed the robot has no IMU at this point in the design.

**2.10 — A network built for implicit SLAM.** Added a permutation-invariant set
encoder on the cloud, landmark attention over a rolling window of recent encoder
latents, a 2-layer GRU with a residual skip. Smaller than before (~2.67M params).
**Reverted later (too slow, did not help).** An 8k smoke showed heading error
*moving* for the first time, but the full run showed the same collapse.

### Part 3 — binned scan + odometry anchor + two-phase training

**3.1 — The plan (8 coordinated, RTSG-verified changes).** The plateau is because
the task — global self-localise from a 1-ray-per-step throttled sensor, blind
placement, no known start — is near-unsolvable. Changes: a **binned range scan**
(64 bins × `[range, age]` in the odometry-world frame) replacing the point cloud;
the raw dead-reckoned pose carried as a frame anchor, odometry seeded at fixed
`(0,0,0)`; the auxiliary head predicts the **room↔odometry transform residual**;
a heading curriculum (spawn heading ±30° → ±180°); a `W_HOLD` centring reward; a
circular-Conv1d scan encoder; **two-phase training** (`--pretrain-loc N`); tuned
config. **The binned scan, `W_HOLD`, `num_envs=48`, and `--pretrain-loc` survive
to the end.** `check_obs_parity.py` is introduced here as a standing check.

**3.2 — Pretrain stalls.** Under an auxiliary-only loss the untrained policy rams
walls, episodes are 2–4 s, and the scan never accumulates. Fix: keep a small
policy signal in phase A so the policy learns not to crash immediately. **Kept.**
*New problem:* localisation then degraded as the curriculum approached full
difficulty.

**3.3 — Bearing-preserving scan encoder.** The encoder was global-pooling the
bearing axis, throwing away "which wall is at which bearing" before heading could
converge. Replaced with three circular Conv1d layers, stride-2 downsampling, no
global pool. **This encoder shape lasts to the end.** *New problem:* worked at
low/mid curriculum, collapsed at full difficulty — the heading curriculum had
made true heading correlate with position, and the net learned a cheat that
broke when heading went independent.

**3.4 — `--resume-weights-only` + branch fix.** Added a resume mode that loads
weights but resets the step counter (fresh curriculum + schedules). Deleted the
heading curriculum (spawn heading fully random at all points); deeper auxiliary
head; raised `aux_head_coef`. **All three survive to the end.** *New problem:*
held to cur ~0.4 (twice as far as any pre-plan run) then collapsed.

**3.5 — Combined pretrain + phase B + idle bump.** Ultrasonic was stuck in the
freeze basin during pretrain (the turret barely moves, so the scan gets no
parallax). Raised `W_IDLE` and the idle threshold. **`W_IDLE = 0.06` survives to
Session 2.**

**3.6 — Cross-attention landmark matcher.** Localisation degrades at full
curriculum across every recipe. From an open-area blind spawn the scan shows a
near-rectangle (~180° ambiguous); the only symmetry-breaker is the asymmetric
cone layout, and an MLP concatenating the cone map is far too weak a *matching*
mechanism. Added cross-attention: the scan's per-bearing conv tokens query
learned embeddings of the 14 cones + goal + 4 room corners (all from the
observation → RTSG zero). **This stays in the network through Session 2.** *New
problem:* cross-attention did not break the ambiguity.

### Part 4 — escalating the network, then pivoting off heading

**4.1 — Landmark-attention escalation.** Two attention heads, a per-token
observed-range channel, the four wall segments added as landmarks. **The
multi-head and wall-segment landmarks stay.** *New problem:* sixth identical
failure. Across six architectures: position always converges (~0.14), heading
never gets below ~0.4.

**4.2 — The pivot: auxiliary predicts position only.** Absolute heading is not
recoverable from a near-rectangle's scan + map. Dropped the heading target.
Superseded by 4.3. *New problem:* position held, but success still declined as
the curriculum approached full difficulty.

**4.3 — Mod-π heading target.** The heading failure signature is an antipodal
(~180°) ambiguity. Predicting heading *mod π* (`cos 2θ, sin 2θ`) is invariant to
exactly that; the policy resolves the 2-way sign by ordinary policy gradient.
**The mod-π target survives to the end.** *New problem:* first positive
divergence — LiDAR heading error held 0.40–0.55 past cur 0.5 — but
success still converged to the same ~4–6% floor. The bottleneck moved
*downstream* of localisation.

**4.4 — `W_APPROACH` 6→12 (attempted, reverted).** A stronger dense goal gradient
**failed `check_reward.py`'s non-farmability invariant** (crash-at-goal return
55.6, must be ≪ 25). The safe ceiling given the other weights is ~6.4, so 6.0 was
already maxed out. A clean dead end.

**4.5 — Raise entropy (attempted, reverted).** Entropy is not the lever — LiDAR
success monotonically declined over ~350k steps.

**4.6 — Explicit forward-sign classifier.** Mod-π resolves the heading *axis* but
not *which end is forward*. Added a `fwd_logit` output (BCE against `cos(dyaw) ≥
0`). **The sign classifier survives to the end.** *New problem:* eighth
consecutive failure of the same shape — the sign held through mid-curriculum then
degraded past cur 0.7–0.8.

**4.7 — Human compass sector at power-on (attempted, reverted).** Added a
quantised 8-sector heading fix as a power-on human input. **Reverted entirely** —
deploy must build the localisation itself, not take a human compass reading.

**4.8 — Heuristic wall/cone edge-score (superseded).** Each scan bin gains an
`edge_score` channel (how much its range dips below its neighbours' — cones dip
sharply, walls do not). Deterministic, from range values already in the scan.
**The edge-score channel survives to Session 2.** *New problem:* it is a cheap
sharpening, not the *learned* classifier intended; and sharper cone-matching
targets position, which was never the failure.

**4.9 — Learned wall/cone classifier.** A privileged per-episode cone/wall label
(from the sim's own beam-cast, `info["cone_gt"]`, **never in the observation**);
a per-token wall/cone logit in the scan encoder, computed from scan features
alone, so **it runs in the exported ONNX**. BCE loss, new standing check that
the classifier tensors are present in the ONNX graph. **This survives to the
end.**

### Part 5 — end of session 1 (R21–R24)

**5.1 — R21.** Ran the learned-classifier recipe to 4M steps, both sensors. New
standing rule: a fixed 4M budget first; extend only if the trajectory plausibly
extrapolates into 85–95%. *Result:* heading error stayed 0.52–0.69, in-training
success 1–5%, `eval.py` 0.0–0.7% cleared. Deterministic `hero` was a **pure
freeze** even though live logs showed nonzero collision — a new failure class.

**5.2 — R22: entropy-anneal fix.** The deterministic policy mean had collapsed to
a freeze/hedge that stochastic training noise was masking. Root cause:
`ent_final_frac = 0.5` kept the entropy bonus at ≥ 50% strength through the whole
run, so the learned action spread never had to shrink. Changed it to 0.05.
**Kept for the rest of the project.** The freeze signature is gone. *New
problem:* clear-rate still 0.0–1.7% — a moving, committed policy that still
cannot self-localise drives the wrong way.

**5.3 — R23: localisation estimate → policy input.** Route the auxiliary head's
own 5-dim output back into the policy latent within the same timestep. Its
computation reads only the observation, so **it is now kept in the exported
ONNX** (on the classifier precedent). This is a deliberate RTSG-rule
reinterpretation: the auxiliary head goes from "never exported" to "real exported
non-privileged component; privileged *target* only". `verify_ch27.py` added as a
standing check. *New problem:* `eval.py` 0.0–0.3%, `hero` a pure freeze again —
feeding a noisy heading estimate into the policy is no better than making it
infer that noisy estimate implicitly.

**5.4 — R24: operator absolute heading at power-on (deploy-spec change,
reverted).** The one remaining lever changed the deploy contract. For the first
time all project, heading error *moved* (LiDAR ~0.33). **But the policy collapsed
into a total freeze** — ~96% timeout, `eval.py` 0.0/0.0/0.0/100.0 on all four
sensor×course combinations. Handing the policy a good heading made "do not move"
strictly dominant. **Reverted at the start of Session 2** — deploy must be fully
blind. *Split diagnosis:* localisation is solvable; navigation is a policy/reward
freeze basin. End of session 1, criterion not reached (best real `eval.py`
across R21–R24: 1.7%).

### Part 6 — session 2 (R25–R33 + behaviour cloning)

**6.1 — `W_FAR` (R25).** From the R24 curve: the policy *can* drive at low
difficulty but progressively freezes as the curriculum ramps, because
`W_APPROACH·(prev_gd − gd)` telescopes exactly to zero on a freeze. Added `W_FAR`
— a non-telescoping penalty every step the footprint is not in the goal disc — so
a freeze far from the goal is no longer safe. Raised `W_IDLE` to 0.10. **Kept —
`W_FAR` broke the R24 freeze basin.** *New problem:* the un-frozen blind policy
is a flailing driver (~1.5% cleared) — it needs to know where the goal is.

**6.2 — `SpinLocalizer` (new).** The operator-supplied heading (5.4) was reverted, so blind
self-localisation is needed without learned SLAM and without a human input. On
power-on the robot holds completely still ~1.6 s while the sensor head sweeps;
the sparse `(bearing, range)` stream is accumulated, then a **Monte-Carlo
scan-match** against the known room + 14-cone map recovers `(x, y, yaw)` plus
confidence — a precomputed coarse hypothesis grid (0.40 m / 7.5° over 360°) plus
two local refines; short returns weighted 3× to break the ~180° flip. Not a
chassis spin — with no encoders, an open-loop turn would drift 10–30° and smear
the cloud; holding still keeps the frame offset equal to the constant spawn yaw.
Integrated into `env._startup_localize()` and `policy_runner`'s power-on routine,
byte-identical, so **RTSG stays zero**. **Kept — blind global self-localisation
is solved** (LiDAR ~85% of placements resolve to < 5° / < 10 cm). *New problems
solved in the same pass:* ultrasonic was near-random (the 30°-wide HC-SR04 cone
reports the nearest surface in ±15° but the matcher cast a pencil ray) — fixed by
predicting range as the minimum over a 9-ray fan with a wider σ, giving ultrasonic
~84% resolve < 10°; and the ~0.4 s per reset that the spin added was mitigated
with a float32 / cone-loop / coarser-grid speed pass and a
`localize_on_reset=False` flag for the reward tests.

**6.3 — R26 (localiser + `W_FAR`).** Out-of-bounds fell 25% → 6% (the policy
learned the room boundary), but success declined 25% → 13% and collision rose to
55% as the curriculum ramped — *worse* than blind R25. With the goal direction
known, the policy **beelines straight through the cone field**. The reward has no
cone-avoidance gradient, only −10 on contact.

**6.4 — Reference-nav dense terms (R27).** From published DRL navigation work:
three privileged per-step terms under a master switch — `K_FWD` (reward speed
toward the goal, heading-gated so orbiting earns nothing), `K_SPIN`
(anti-pirouette), `K_PROX` (penalty within 0.45 m of a cone — the missing "ease
off" gradient). **The terms and the switch survive.** *New problem:* helped
briefly, then collision reverted to 50–62% — `K_PROX` was 7× weaker than the
collision penalty it was meant to pre-empt, and too narrow to steer a 0.3 m/s
approach.

**6.5 — Stronger collision + proximity (R28).** `W_COLLIDE` 10 → 25 (a mid-field
crash must net clearly negative), `K_PROX` 0.05 → 0.18, `PROX_D` 0.45 → 0.75 m.
*New problem:* over-suppressed — collision dropped to 24% but the policy balks
(timeout 55%+, success declining). R25–R28 now bracket it: weak → crash,
strong → freeze, middle → ~20%.

**6.6 — Free the final approach + non-telescoping closing pull (R29–R30).** The
goal disc is ringed by five cones, so a proximity penalty there made R28 balk at
the final gauntlet. `W_COLLIDE` 25 → 14; `K_PROX` gated off within 1.5 m of the
goal; a new `K_NEAR` closing pull through the final stretch. **The terms
survive.** *New problem:* R29 went back to a beeliner; R30 (with an entropy bump
and a fast curriculum) hit the same ~15–17% plateau. Entropy sweeps (0.02–0.045)
and curriculum-speed sweeps (250k–1.1M) do nothing.

**6.7 — Egocentric polar goal in the observation (R31).** The canonical DRL-nav
stack feeds ~20 raw body-frame laser bins plus `[goal_dist,
goal_bearing_rel_heading, prev_v, prev_w]` — an *egocentric polar goal*. Appended
three slots: `min(goal_dist/diag, 1)`, `cos(gbear)`, `sin(gbear)` from the
localiser-seeded pose. **OBS_DIM 235 → 238**; the network's proprioception width
auto-widens, no network edit. RTSG re-verified. **The polar goal is kept.** *New
problem:* R31 plateaued/declined to ~13%; its checkpoint (killed before full
difficulty) collapsed on `eval.py` `hero` (0% cleared / 98% out-of-bounds).
Killing runs before full difficulty was a recurring mistake this session.

**6.8 — Behaviour cloning (`expert.py` + `bc_pretrain.py`, new).** Seven PPO
configs, ~20% ceiling — PPO is not discovering the weave. Added a *privileged* A*
planner on a coarse occupancy grid of the known cone map plus pure-pursuit
(training-only; never imported by `policy_runner`, never exported). A first
potential-field version trapped in local minima (82% timeout); the tuned A*
version clears 64% / 0% collision standalone. `bc_pretrain.py` rolls the expert
through the vectorised env at full difficulty and regresses the policy mean onto
the expert action. **Both files are in the repo as the documented path forward.**
*New problem:* the clone MSE converged 0.05 → 0.011 but the closed-loop policy
still cleared 0–5% — the imitation is on the *localiser-seeded* observation, not
the expert's privileged true pose (~20% of episodes the localiser flip makes the
polar goal point backward), and there was no time to drive MSE < 0.003 and then
PPO fine-tune.

**6.9 — R32 → R33 (final uninterrupted runs).** Every deterministic *and
stochastic* evaluation at full difficulty clears 0–5% — navigation is
not learned, not a mean/noise artifact. R32 (entropy 0.02) degraded to 6%
success / 42% out-of-bounds by cur 0.67; R33 (entropy 0.035) reached full
difficulty at ~3.5% in-training success. Final `eval.py` (300 episodes,
deterministic):

| Course | Cleared | Collision | Out-of-bounds | Timeout |
|---|---|---|---|---|
| `hero` | 0.7% | 69.3% | 30.0% | 0.0% |
| `heldout` | 0.7% | 28.7% | 70.7% | 0.0% |
| `random` (placed anywhere) | 4.3% | 46.0% | 49.7% | 0.0% |

Criterion not reached (0.7% vs 85%). Failure mode at full difficulty: collision +
out-of-bounds ≈ 95–99%, timeout ~0% — the policy drives decisively at the goal
and into a cone or the wall. No ultrasonic policy was trained (the CPU budget
went to the localiser, nine LiDAR runs, and behaviour cloning).

### What stayed invariant across every iteration above

- **The shared observation and driving code stayed byte-identical** between sim and robot. `check_obs_parity` (1e-6), the spawn regression
  (byte-identical), the ONNX seq-vs-streamed check (5e-7, correct I/O, no
  privileged target), and `check_reward` were re-run green after every network /
  observation / environment / reward change, for the whole project. Those checks
  covered the shared code, not the physical model; the Session 6 audit later found
  and corrected several places where the simulated robot did not match the
  physical one.
- **The sensor model, `V_MAX`, `W_MAX`, `HOLD_S`, `EP_LEN_S`, `DT`, and the
  wheelbase were never touched.**
- **Position localisation always converged** (`locP` ~0.08–0.25). **Absolute
  heading never did** from geometry alone — solved only by the Session-3 explicit
  geometric localiser (still spin + scan-match).
- **In-training success was never a safe proxy** for the real `eval.py` bar — it
  ran 2–25% on the favourable curriculum-ramp spawn distribution while the true
  fixed-course number was 0–5% until the hybrid pipeline.
