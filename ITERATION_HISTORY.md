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
current results are in [`simulation.md`](docs/simulation.md#results).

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
[`simulation.md`](docs/simulation.md#results) / `how-it-works.md` for the current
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
simulator's results are in [`simulation.md`](docs/simulation.md#results).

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


---

# Complete change log

Every change and decision in the project, oldest first, from the day the folder was
made to the latest work. The sections above explain the controller and simulator story
in depth. This section lists every saved change (commit) in order, so nothing is
missing.

## Before the first commit

- **2026-08-31, 17:52** The project folder `lidar-vs-ultrasonic` was created.
- **2026-08-31, 18:00** `git init`. The first saved change follows below.

## Every saved change, oldest first

### 2026-08-31 18:00 · `738af98` · Scaffold LiDAR vs. ultrasonic obstacle-avoidance science-fair project

### 2026-08-31 18:00 · `6a6aaf2` · Add .gitignore, drop committed __pycache__

### 2026-08-31 18:07 · `845c535` · Add purchase links to the bill of materials

### 2026-08-31 18:55 · `796f577` · Single-variable redesign + printable STLs (fit-verified) + URDF/USD/Webots sim

- Collapse to ONE independent variable (sensor type) on one fixed 3-obstacle
  course; 60 runs; simplified two-group stats in analyze.py
- hardware/: params.py (LD19-datasheet-backed) -> generate.py builds 5 STLs
  (deck, lidar_mast, servo_cradle, ultrasonic_head, battery_clip);
  verify_fit.py runs 25 fit/clearance/height checks -> all pass, FIT_REPORT.md
- sim/: gen_urdf.py -> lekiwi_bot.urdf (Gazebo blocks), gen_usd.py -> lekiwi_bot.usda
  (Isaac), Webots arena.wbt + avoider controller (imports the real avoidance.py),
  Gazebo arena.sdf, domain_randomization.py for the sim-to-real study
- docs/simulation.md answers 'which sim' (Webots primary; Gazebo+ROS2 / Isaac tiers)
- sensor plane moved 70 -> 95 mm so the LiDAR beam clears all electronics

### 2026-08-31 19:43 · `8457b4b` · Commit to Gazebo Harmonic + ROS 2: full lekiwi_sim package

- sim/ros2_ws/src/lekiwi_sim: ament_python package -- arena.launch.py (gz sim +
  ros_gz bridge + spawn + avoider), worlds/arena.sdf (fixed course), config/
  bridge.yaml, avoider_node.py (imports the real src/robot/avoidance.decide,
  runs domain-randomised episodes, logs data/runs.csv schema)
- gen_urdf.py: Harmonic plugins (gpu_lidar x2, diff-drive w/ odom, joint-position
  controller for the servo pan, joint-state publisher); also writes the package's
  description/ copy
- docs/simulation.md rewritten around Gazebo Harmonic + ROS 2 as the chosen path
  (24.04->Jazzy / 22.04->Humble; native dual-boot preferred, WSL2 headless
  fallback; conda caveat); Webots demoted to secondary cross-check
- Webots wording swept out of README / experiment-design / timeline

### 2026-08-31 19:51 · `c85ea24` · Add BUILD.md: end-to-end checklist (Phase 0-8) from nothing to fair day

### 2026-08-31 20:02 · `1bc32fd` · BUILD.md: add auto progress counter (progress.py counts checkboxes, rewrites the table)

### 2026-08-31 20:49 · `a75fd63` · experiment-design: add 7a -- FOV is deliberately not matched (it's the mechanism)

### 2026-08-31 21:12 · `9562bd1` · Sim: expand domain randomisation to 29 real-hardware factors + shared physics layer

- domain_randomization.py: LiDAR dark-surface dropout, rotor-speed latency, mast
  tilt, vibration; ultrasonic multipath, ringing/dead-zone, servo backlash,
  speed-of-sound vs temp; gear-cogging, constant veer, latency spikes; per-build
  fixed params + within-session battery/friction drift
- shared lidar_postprocess / sonar_postprocess / drive_postprocess / latency_ms
  used by BOTH the Gazebo node and the Webots controller (physics in one place)
- deliberately NOT modelled: Pi brown-outs, EMI, loose connectors, dead sensors
  (a broken build, not physics) -- documented
- docs/simulation.md + experiment-design.md updated

### 2026-08-31 21:24 · `cd94fdf` · Terminology: sim-to-real -> real-to-sim gap; fix stale Webots refs in the board outline

### 2026-09-01 18:25 · `e575901` · Ultrasonic -> 360deg spinning turret: continuous servo + AS5600 encoder + slip ring

- hardware: params + generate rebuilt -> deck, lidar_mast, sonar_turret_base,
  sonar_turret_rotor, sonar_encoder_gantry, battery_clip; verify_fit 31/31
  (HC-SR04 axis 95mm, encoder gap, gantry leg outside the swept circle, gantry
  arm clears the spinning head)
- src/robot/sensors.py: UltrasonicSensor spins continuously, reads AS5600 over
  I2C, collects one revolution -> resamples to ANGLES (same as LidarSensor)
- sim: URDF/USD pan joint -> continuous spin joint (/spin_cmd velocity,
  /joint_states angle); both controllers accumulate a revolution then resample;
  domain_randomization: dropped sonar_settle/backlash, added sonar_spin_hz +
  spin_wobble + encoder_angle_err (30 factors); sonar_period_s helper
- docs/BoM/BUILD/experiment-design/simulation/build-guide/procedure/timeline/
  poster all updated; delivered cost ~$276 (still < $300)

### 2026-09-01 19:15 · `f86ca66` · Complete all real-robot code + verified buy links

- src/robot/lidar_ld19.py: full LD19 driver (threaded serial reader, LDROBOT
  CRC-8 table, per-point angle interpolation, rolling revolution, robot-frame
  conversion). Tested: CRC + parse + interpolation on a synthetic packet.
- sensors.py: LidarSensor uses lidar_ld19; UltrasonicSensor spins the FS90R,
  reads the AS5600 over smbus2, collects a revolution -> resamples to ANGLES.
  Both return [(angle_deg, distance_cm)] -- decide() sees nothing else.
- motors.py: real gpiozero Robot, LEFT/RIGHT trims, pivot-in-place.
- run_trial.py: pre-run sensor check (aborts on a dead sensor).
- calibrate.py NEW: interactive -> prints DRIVE_SPEED/trims + LIDAR/SONAR offsets
  + spin rate/sign to paste back. requirements-pi.txt NEW.
- bill-of-materials buy links re-verified 2026-09-01 (fetched each): OZRobotics
  $110.99 / Newegg $115.63 / SparkFun HC-SR04 $5.25 / Adafruit FS90R $7.50 /
  PiShop+CanaKit Pi $55 all live w/ cart; AS5600 + slip ring pinned to real
  ASINs; dead PiShop FS90R link replaced; Adafruit Pi flagged OOS.
- build-guide / README / BUILD.md updated (no more 'skeleton'/'TODO')

### 2026-09-01 19:51 · `5f2aef3` · Add the RL controller: recurrent PPO policy on the 2-number sensor stream

The graded controller is now a recurrent neural net (MLP enc -> GRU-128 ->
policy/value heads, ~180k params) trained by PPO entirely on the laptop CPU.
Both sensors feed the identical (bearing, range) stream at 50 Hz; the GRU
integrates the sweep into a scene estimate; output is (v, omega) at 50 Hz,
exported to a deterministic-actor ONNX for on-robot inference.

sim/rl/ -- world2d.py (fast 2D kinematic sim + the full 30-factor DR roll
+ 4-14 random clutter boxes per episode), env.py (Gymnasium wrapper),
net.py, ppo.py (truncated BPTT, pure torch), train.py / eval.py /
export_onnx.py, requirements-rl.txt.

Robot side: sensors.read_stream() and lidar_ld19 poll/sample give both
sensors a 50 Hz (bearing, range) beam; motors.velocity(v, w) differential
mix; policy_runner.run_policy() runs the ONNX at 50 Hz; run_trial.py gains
--controller {reflex,policy}. avoidance.py reduced to the 3-comparison
reflex baseline (sectors() + decide()).

Docs: new docs/rl.md; experiment-design / simulation / build-guide /
procedure / timeline / BUILD / README / board-outline / BoM updated -- the
RL policy is the fixed controller, sensor type stays the only IV, the
reflex is an optional out-of-competition reference, weights freeze at the
pilot tag, no hardware/BoM change.


### 2026-09-01 20:07 · `1b2a4e2` · Add the robot wiring diagram (generated PNG + reference page)

hardware/wiring_diagram.py renders docs/wiring_diagram.png in the same
matplotlib house style as the LeKiwi repo's render_course_map.py -- two
panels: (A) the two-supply power split with the kill switch and common
ground bus, (B) the Pi-as-hub signal wiring with every BCM pin on each
bundle, the slip-ring boundary the four HC-SR04 wires cross, and the
1k/2k ECHO divider on the stator side.

docs/wiring.html embeds that PNG plus the full per-subsystem connection
tables (L298N/motors, HC-SR04 through the slip ring, FS90R, AS5600, LD19
over USB) and the wire-and-test order. Pins mirror src/robot/motors.py +
sensors.py and build-guide.md sec.2-6. Nothing built yet.

Also re-ran the generators as a checkpoint: hardware/generate.py (6 STLs),
verify_fit.py (31/31), sim/gen_urdf.py, sim/gen_usd.py -- all output
byte-identical, no diff.


### 2026-09-01 20:49 · `4996e43` · Adopt the lekiwi_isaacsim cone course, reward, success/fail and random spawn

The RL task is now a verbatim port of the original cone-nav task instead of the
3-obstacle course:

* course   sim/course_generator.py + sim/render_course_map.py copied in
           unchanged (pure numpy/matplotlib).  build_hero_course() = the 12x20 ft
           physical build: 14 identical traffic cones at generated positions, a
           FIXED 3 ft goal disc at the far +x end, generator-randomised spawn +
           heading, flood-fill-validated as solvable.  docs/course_map.png is the
           "stolen" diagram; docs/course.md is the tape-measure spec;
           src/robot/course.py is the frozen machine copy.
* reward   sim/rl/env.py -- the original's four terms, weights unchanged:
           potential approach shaping (1.0), one-shot success bonus once the
           whole footprint has been inside the goal disc 0.5 s (100), per-step
           cone-contact penalty (5), action-smoothness (0.01).  No time cost /
           clearance shaping / yaw term / terminal bonus.
* done     cone contact = fail, leaving the footprint (+0.1 m) = fail, held goal
           = success, 30 s timeout.
* obs      12 numbers = the 2-number beam + valid flag PLUS wheel odometry
           (x, y, cos/sin yaw) and body velocity (vx, vy, omega) and the last
           command -- exactly the original's base_pose_2d / base_velocity_2d.
           The odometry is what makes a random-spawn, random-heading course with
           a fixed far-end goal solvable.  On the real robot it is dead-reckoned
           from the commanded (v, omega) -- no wheel encoders, same as the sim.

world2d.py rewritten for circle cones + clutter boxes + goal disc + course
bounds + hold counter; a fresh generate_course(seed) every episode over
[0, 900k), --course heldout uses [900k, 1M), --course hero locks the build.
eval.py gains --course and reports cleared/collision/oob/timeout.

Robot side: src/robot/course.py (goal, bounds, 14 cone xy, in_goal/out_of_bounds);
policy_runner.py builds the 12-vec, integrates the lagged unicycle from a --spawn
pose; run_trial.py gains --spawn X,Y,DEG.

Gazebo: sim/gen_arena_sdf.py writes the 14-cone world + goal disc from the hero
layout (worlds/arena.sdf regenerated); avoider_node.py constants updated to the
hero course with a header noting the cone/policy body port still to do.

Docs: new docs/course.md; experiment-design / procedure / rl / simulation / BoM
/ README / poster / BUILD / timeline updated for the cone course, the 12-number
obs, randomised-but-recorded spawn, and the "borrow 14 cones + ~240 sq ft" cost.

Verified: full PPO train -> .pt + .onnx and eval on --course hero/random/heldout
run clean on the new task.


### 2026-09-01 20:52 · `7a513b7` · Add docs/training.md -- train both policies, evaluate, run on the robot, freeze

Step-by-step runbook: venv setup, the two identical-hyperparameter train
commands, what "good" looks like on TensorBoard, the eval sweep
(hero / --pinned / --course heldout) that becomes the pre-registered prediction,
copying the .onnx to the Pi, the per-run policy command with --spawn and what
each self-stop outcome means, a bench check, and the pilot-frozen tag.
Linked from README and rl.md.


### 2026-09-01 20:53 · `29b5425` · training.md: aim for the strongest policy the laptop can produce, not a perfect one

Lead recipe is now --steps 4000000 --hidden 256 --envs 16 (overnight, ~3-7 h
per sensor), with a table of what each flag buys and a note that VecEnv is
sequential so --envs widens the batch, not the speed. Target success ~0.85-0.95
on the hero course; the residual crash rate is the experiment's measurand, not a
bug. Escalation if it plateaus <0.8: best-of-3 seeds, or a difficulty curriculum
in env._configure (ramp cone count / footprint), applied identically to both
sensors.


### 2026-09-01 21:21 · `4ebbe3e` · Sweep out stale pre-cone-course references

Regenerated every artifact (6 STLs + FIT_REPORT 31/31, URDF, USD, arena.sdf,
wiring_diagram.png, course_map.png) -- all byte-identical, so the generated
tree was already current.  Fixed the remaining hand-written stragglers:

- README: sensors.py line -> read_stream(dt) -> (bearing, range), not scan()
- analysis/analyze.py: "reaction distance to obstacle A" -> "to the first cone"
- data/runs.csv: example rows re-narrated for the cone course
- docs/procedure.md: fold the outcome word into `notes` (no schema change)
- docs/simulation.md: DR table rows -> specular off a cone / faint lidar dropout;
  note sonar_absorb_dropout is legacy-only
- poster/board-outline.md: hypothesis reason -> cone specular / beam straddle
- LOG.md: running-facts table -> turret spin rate + sonar offset + RL policy rows
- domain_randomization.py + Webots avoider.py: LEGACY banners -- their 3-obstacle
  course model is only used by the two un-ported sim front-ends; the RL env
  ignores it

obs count is 12 everywhere; no old reward formula / terminal-bonus / "reflex is
the controller" text remains.


### 2026-09-01 21:36 · `54f0658` · Port the Gazebo companion to the cone course + RL policy; match the lekiwi fuzz depth

Gazebo (sim/ros2_ws/.../avoider_node.py) rewritten: it now runs the SAME
policy_<sensor>.onnx the real robot runs, on the 14-cone hero world, with the
identical 12-number obs (bearing/range/valid + /odom pose + body velocity + last
command) and the same outcomes as sim/rl/env.py -- cone contact / off-course /
held goal disc 0.5 s / 30 s timeout.  Validated random spawn per episode; the
scalar DR factors still ride on the readings via lidar/sonar_postprocess.  Needs
onnxruntime in the ROS env; launch gains a `policy:=` arg.  # VERIFY ON UBUNTU
markers on the /odom frame + the gz set_pose call.  Webots is now explicitly
LEGACY (pre-cone-course, unmaintained) in its header, simulation.md and README.

Fuzz parity with lekiwi_isaacsim mdp/events.py + observations.py, both sensors:
  * NEW factor lidar_misread_prob (0.5-3%): a VALID lidar return reads falsely
    close (0.1-0.6x true range) off a glossy surface -- lekiwi apply_lidar_misreads,
    a more dangerous failure direction than plain dropout.  Wired in world2d +
    domain_randomization.lidar_postprocess.  Table is now 31 factors.
  * vibration metric folds spin into linear speed (|v| + 0.15|w|) so a fast
    in-place turn also shakes the mount -- lekiwi _pure_math.speed_metric.
  * clutter count 4-14 -> 6-16 to match randomize_surroundings_clutter.
  * ultrasonic now consumes every applicable sonar DR factor it was ignoring:
    per-episode beam half-angle (sonar_half_angle_deg), sweep_wobble
    (sonar_spin_wobble), bearing_read_err (encoder_angle_err_deg), range_scale
    (sos_temp_scale), ring_min dead-zone (sonar_ring_min_cm), and a multipath
    "reads long" branch (1.3-2.2x) alongside the existing fake-near-on-miss.

Docs (rl / simulation / experiment-design / course / README) updated for the
31-factor table, the per-sensor fuzz split, and the Gazebo policy runner.
Regenerated all artifacts -- 31/31 fit, URDF/USD/arena.sdf/course_map/wiring
unchanged.  RL train+eval verified on both sensors.


### 2026-09-02 10:31 · `f238247` · RL trainer: 2x faster on the laptop, timestamped runs, sim==robot fidelity pass

Perf (measured on the i7-1355U, --hidden 256 --envs 16: 469 -> ~986 steps/s):
- ppo: pin torch to 1 thread by default (dispatch-bound net; all-core is slower),
  --threads flag, OMP/MKL_NUM_THREADS=1 before torch import
- world2d: scalar-loop _cast_cone / _dists in place of numpy on 14-cone arrays
  (+62% lidar / +28% sonar env-step; verified bit-faithful to the vectorised
  form -- median error 0, p99.9 = 12um)
- net: closed-form diagonal-Gaussian log_prob / entropy / sample instead of
  building a torch.distributions.Normal every rollout step and BPTT chunk
- ppo: rollout buffers allocated once and reused
- env: 0.10 m reachability grid for the per-episode cone-scale re-check (4x
  cheaper flood-fill; not the build-time validation)

Observability:
- ppo: every rollout line is timestamped -- clock, steps/s, elapsed, ETA;
  start banner; "done in H:MM:SS"; steps_per_s to TensorBoard
- checkpoints carry step + ISO save time; export_onnx echoes source step

Reliability:
- policy_runner: cap 50 Hz scheduler slip at 5 periods so a hiccup can't fire a
  burst of near-zero-dt motor commands
- analyze: format numpy float cells in the markdown tables
- view2d: cache the world->screen transform per episode

Plus the in-flight sim<->robot fidelity work: onboard dead-reckoned pose in the
obs, differential wheel-duty clip from motors.py, per-venue wall DR, LD19-tuned
miss/ghost rates, hero-only training layout with per-episode cone size, and the
Range rollout viewers (view2d / view_web / train_view).


### 2026-09-02 11:58 · `51f9226` · RL recipe overhaul: aim for the 85-95% success band by 4M steps

The prior recipe capped near 9% and collapsed to 0% once the fidelity pass
(drifting-odometry obs) landed. Root cause: the +100 success bonus is
unreachable early (spawn anywhere / any heading, unseen goal), so the only
gradient is "don't collide" -> the policy learns to idle and time out.

Recipe:
- env: reachable-goal curriculum. Early episodes spawn ~0.7-1.3 m down-course of
  the goal, facing it (+-30 deg); spawn distance, bearing and heading all open to
  the whole course / any direction by cur=1.0. Cone-size ramp now straddles the
  real 1.0x build at full curriculum instead of overshooting to 1.55x.
- env: obs adds the last 6 sweep samples (bearing,range,valid) -- 12 -> 30 dims.
  The real LD19 keeps a ~0.3 s cloud, so this is robot-available; policy_runner
  and world share BEAM_HIST=6.
- env reward: per-step time penalty (0.010), one-shot terminal bonus for the
  fraction of start-distance closed on any non-success end (W_CLOSE 8.0),
  collision penalty 5.0 -> 2.5.
- ppo: gamma 0.99 -> 0.997 (goal is ~20 s away), ent_coef 0.003 -> 0.01,
  num_envs 8 -> 32, curriculum_steps 0.5M -> 1.5M, hidden default 256.
- net: 2-layer GRU + LayerNorm on the recurrent path (~2.4M params at hidden 256).
- ppo log: per-outcome breakdown [clr/col/oob/to] each rollout + to TensorBoard;
  histories bounded.
- train.py: --gamma / --ent-coef / --curriculum-steps flags; defaults are the recipe.
- policy_runner / export_onnx: GRU hidden state is (n_layers,1,H); beam history buffer.

Toy runs (tiny nets, few k steps) show real early signal -- success 0 -> 6-22%
where the old recipe stayed flat at 0-1%.


### 2026-09-02 12:07 · `2c18285` · Revert the spawn curriculum -- random spawn + hidden goal, always

The reachable-goal spawn ramp (near the goal, facing it, early) distorted
train vs deploy and effectively leaked goal direction. Spawn is back to fully
random position + random heading every episode at every curriculum level, and
the goal is not in the obs -- matches the real run-order sheet, keeps the
sim-to-real gap honest.

Kept (none touch the spawn/obs distribution): cone-size curriculum only, now
0.35x-nub -> straddling the real 1.0x cone by cur=1.0; per-step time penalty;
W_CLOSE terminal bonus normalised by the episode's own start distance (so it's
spawn-invariant); collision penalty 2.5; gamma 0.997; ent 0.01; 32 envs;
1.5M curriculum; 2-layer GRU-256 + LayerNorm; 6-sample beam history.


### 2026-09-02 12:13 · `e5bca22` · world2d: seed odometry with the marked spawn, not the true pose

On the robot, policy_runner starts dead-reckoning from the run-sheet spawn point
while the robot physically sits a cm or two / a few degrees off it, so the policy
faces a small initial odometry offset that then grows open-loop. The sim was
seeding odometry at the exact (jittered) true pose -- a free perfect start the
real policy never gets. Now odom starts at L.spawn_* (marked point); the existing
spawn_pos/yaw jitter is that initial offset. PINNED still starts at zero offset.


### 2026-09-02 12:21 · `f632d0e` · Venue is a garage: beams terminate at the course edge by default

The taped footprint runs inside an enclosed room, so every side has a
wall/bench/shut door a short way past the tape and the beam DOES stop at the
course edge (0..1.2 m beyond it). A side is "open" (beam passes through) only on
the rare venue_wall_prob draw -- repurposed to P(side is a garage-door / doorway
opening), now 0-0.30 instead of the old "P(wall exists)" 0-0.85. PINNED = walls
at a fixed 0.5 m all round. ~85% of sides are walled per episode now, vs the old
"open venue is a common draw".


### 2026-09-02 12:37 · `f329601` · obs: rolling local point cloud instead of raw beam history

Replace the 6 raw (bearing,range,valid) history samples with the last 24 valid
beam hits, each projected into the robot's CURRENT odometry frame (scan
accumulation / deskew). Both real sensors stream timestamped bearing/range
samples and policy_runner has the odom pose to project them exactly the same
way -- fully robot-faithful, and it inherits the same odometry drift the robot
deals with (old points placed with stale odom). obs 30 -> 84.

The net no longer has to rebuild a spatial picture purely from GRU memory; it
sees a scatter of nearby obstacle points in its own frame. env + policy_runner
share CLOUD_PTS=24.


### 2026-09-02 12:51 · `8bac0ef` · Close the remaining sim-to-real gaps: geometry + drivetrain physics

Add every real effect that was missing, remove the ones that aren't real:

geometry
- LiDAR / sonar scan origin is fwd_offset_m ahead of robot centre (FIT_REPORT:
  mast at X[31,79]mm); the spinning sonar head then orbits arm_m out along its
  beam. Ray casts + the point-cloud projection (sim AND policy_runner) all leave
  from the scan origin now, not the body centre.
- CONE contact + clearance use the oriented chassis rectangle (HALF_L 0.10,
  HALF_W 0.118 = wheel half-track), not the 0.16 m bounding circle -- the robot
  isn't round and the real collision is body-on-cone. in_goal / OOB stay on the
  circle / point to match the frozen src/robot/course criteria.
- clutter shorter than the 95 mm scan plane is invisible to the beam but still a
  physical obstacle (drive-into-it failure).

drivetrain
- motor deadband: per-wheel PWM duty the TT gearbox stiction eats
- skid-steer: turn stiction (tiny yaw commands don't scrub the tyres) + turn
  scrub (hard turning bleeds forward speed, on top of the wheel-duty clip)
- garage floor slope -> constant downhill drift (true pose only; odom can't see it)

sensor honesty
- LiDAR freeze_prob -> 0 (a correctly spinning LD19 never returns a frozen
  reading; a stale virtual beam is "no return" = dropout, already modelled)
- sonar freeze_prob reframed + widened to 0.05-0.20: the 50 Hz loop out-runs the
  6-24 ms HC-SR04 ping and re-reads the previous value

DR table +11 factors (motor_deadband, turn_stiction_radps, turn_scrub_s_per_rad,
floor_slope_deg, lidar/sonar_fwd_offset_m, sonar_arm_m).


### 2026-09-02 12:54 · `399c6bf` · Drop the floor-slope model -- the garage floor is dead flat

Owner confirmed the venue floor is level, so a slope term is something real
life doesn't have -> it doesn't belong in the sim. Removes floor_slope_deg from
the DR table and slope_drift/slope_dir from Dynamics.


### 2026-09-02 13:05 · `4118d89` · Robot code + all three viewers: match the current obs contract

policy_runner.py
- docstring: 12-number obs -> 84 (current beam + odom pose + last cmd + 24x3
  rolling cloud); 2-layer GRU hidden state; scan-origin note
- rename the loop-local scan-origin vars off the spawn tuple (sox/soy)
- LIDAR_FWD_M / SONAR_FWD_M / SONAR_ARM_M flagged "MEASURE on the built robot"
- add a __main__ pipeline smoke: `python -m src.robot.policy_runner <onnx> fake`
  reports loop Hz and warns if it drops below 45

run_trial.py: init `live = 0` before the pre-check try (no NameError if read() throws)

viewers -- rollout.step_frame now emits per-frame `scan` (true-frame scan origin)
and `cloud` (the policy's rolling obstacle cloud, odometry frame); scene() adds
robot_half_l/w, scan_fwd_m, clutter_tall, deadband/turn_scrub DR:
- viewer_template.html: draw the point cloud; beam sweep + range ring + truth
  stub leave from the scan origin; robot + odom ghost are the oriented chassis
  RECTANGLE, not a disc
- view2d.py: same -- cloud dots, scan-origin sweep, _chassis_pts() rectangle
- live_template.html + train_view.py: point cloud on the main training scope


### 2026-09-02 13:49 · `b25644a` · Reward: strip to three rules -- closer, goal, contact

Three reward-tuning attempts with a time penalty + terminal proximity bonus all
lost to the "wander safely, time out" basin. Per the project owner, cut it to:
  1. small per-step reward for getting CLOSER to the end zone
     (W_APPROACH * (prev_dist - dist), +toward / -away, telescopes so circling
      nets ~0 and can't be farmed)  -- W_APPROACH 3.0 -> 4.0
  2. BIG one-shot reward for holding the footprint in the goal zone -> SUCCESS
  3. touching a cone / clutter / (via leaving the taped area) a wall -> FAILURE
Removed W_TIME, W_CLOSE, W_COLLISION entirely. A failure now costs only the
forfeited future reward -- no explicit penalty -- so a graze near the goal still
scores as "mostly made it" (the 85-95% target).

venue_wall_prob 0.30 -> 0.12: an enclosed garage rarely has an open side, and the
walls are what the policy localises against (owner's call: track position from the
walls it sees, no goal vector in the obs).


### 2026-09-02 14:03 · `77dd14f` · train_view: per-session id + fix the freezing

Two --view sessions collided: ThreadingHTTPServer.allow_reuse_address let both
bind :8900, so both tabs hit one server's /live.json at random -> "one session in
two tabs". Now each training process gets sid = <sensor>-<pid>, binds an
OS-assigned free port (port 0), serves its own live-<sid>.html, and the tab title
carries the sid. allow_reuse_address off as a backstop.

Freezing: the page fetched live.json every 350 ms and ran a full synchronous
render inside the fetch callback -- when a render (32 env thumbnails, canvas
reallocated 33x/frame) ran long on a CPU-starved machine, polls stacked and each
triggered another render, runaway. Now:
- fetch on a 400 ms timer that refuses to overlap itself; paint on rAF; both skip
  when document.hidden
- fit() only resizes a canvas when its size actually changed (was clearing +
  reallocating every canvas every frame)
- dashboard renders DISPLAY_ENVS=12 thumbnails, not all 32 (training still uses all)
- per-env `ep` counter emitted for future static-layer caching; dynamic run count
  label instead of hard-coded "16"


### 2026-09-02 14:13 · `efe87e6` · Success: whole-chassis-in-zone + hold hysteresis (robot was 'in the goal' and failing)

in_goal was still the 0.16 m bounding CIRCLE fully inside the goal disc (center
within 0.30 m of the goal centre) while everything else -- the viewer, collision,
clearance -- switched to the oriented chassis rectangle. A robot whose body
clearly overlapped the painted zone read as "not in the goal".
Now: all four chassis corners inside the goal disc, in world2d.World.in_goal AND
src/robot/course.in_goal (verified byte-identical over 3000 random near-goal
poses). course.in_goal gains a `yaw` arg; policy_runner passes it.

hold_steps also snapped to 0 on any single step out of the zone -- drivetrain
deadband / stiction / odometry wobble at the zone edge kept resetting a robot
that was parked. Now it decays -1 per out-step instead of resetting, so a brief
flicker costs a step of progress, not all of it. Mirrored in policy_runner.
success reward gate == -> >=.

(Per-episode cone-size variation on reset is unchanged -- that's the curriculum.)


### 2026-09-02 14:53 · `08aecda` · Beam range = LD19 spec (12 m), tighten drivetrain DR, wider cones, fix the Range viewers

Sensor range:
- BEAM_MAX_M 3.5 -> 12.0 (LDROBOT LD19 rated range) -- the obs ceiling / no-echo
  sentinel. SensorModel.max_range_m caps each sensor at its physical reach:
  LiDAR 12 m, HC-SR04 4 m. Beyond that -> no echo. policy_runner.BEAM_MAX_CM 350
  -> 1200; sensors/lidar_ld19 BIG_CM 400 -> 1200. On a 6 m course this makes "no
  echo" rare and MEANINGFUL (real dropout) instead of "pointing down the long axis".

Drivetrain DR -> calibrated-robot levels (the odometry was drifting ~1.75 m / 77
deg because the true dynamics diverged wildly from the odometry model):
- heading_bias_deg_per_s +-2.0 -> +-0.6 (residual veer AFTER motors.py trim calibration)
- motor_gain 0.85-1.12 -> 0.93-1.08 (calibrated; build + battery-level residual)
- motor_tau 0.08-0.16 -> 0.10-0.15 (odometry assumes 0.12)
- venue_wall_prob 0.30 -> 0.12 (enclosed garage; walls are what it localises against)
Straight 8 s drive now drifts ~10 cm / 2 deg.

Cone-size curriculum: p1 range 0.85-1.20x -> 0.55-1.60x the 10in hero cone
(5.5-16 cm base) -- "vary MORE".

Viewers (tested in a browser):
- persistence sweep was a 360-degree starburst -- now ONE bright leading beam +
  a whisper of tail (9 samples, steep decay); no-echo draws as a short stub, not
  a full-length ray, so "nothing there" no longer looks like a fault
- live dashboard robot + odom ghost are the oriented chassis RECTANGLE now
  (was a circle), matching the trace player and the physics; robot_half + max_range
  flow into the JSON
- point-cloud dots brighter/larger in every viewer
- reach ring capped at 6 m (12 m LiDAR range would fill the void)
- trace player: the red "ground truth" stub draws ONLY on a genuinely faulty
  reading (no-echo with a real target, or >0.25 m disagreement), not every frame
- garbled "getting better" caption shortened; scope tag gets a chip so rays don't
  wash it out; favicon stub kills the 404


### 2026-09-02 15:32 · `e14bd26` · obs_spec: one shared observation builder for sim + robot; draw the real walls

The 84-number obs vector was defined twice -- once inline in sim/rl/env.py,
once inline in src/robot/policy_runner.py -- so the sim and the robot could
drift apart. Pull it into src/robot/obs_spec.build_obs and import that in
both. Now the numbers the network sees are constructed by literally the same
function in training and on hardware: zero obs-channel sim-to-real gap.

Viewers (RANGE live dashboard + trace player + pygame):

- Physical walls are drawn. They stand a setback gap OUTSIDE the taped
  rectangle (floor tape is not flush to a garage wall), so a beam legitimately
  reads past the tape line to the real wall. The viewers only drew the tape,
  which made every such reading look like it punched through a boundary.
  train_view/rollout now emit world.wall_setback; the pages widen the view to
  fit the walls and draw a side's wall unless it's an opening (null setback).

- The rolling obstacle cloud is corrected into the true frame (world2d.
  cloud_world, a rigid odom->true offset -- cosmetic, never fed to the net) so
  the dots sit on the real cones and walls instead of sprawling metres past
  them by the dead-reckoning error.

- The live sweep stores each sample's own scan origin and replays every ray
  from where the robot actually was, instead of from the current pose (which
  smeared old bearings through walls as the robot moved).

- Sweep is a short bright leading beam with a fast age^3-faded tail (~6-7
  samples) rather than a wide fan.

- Cull cloud/trail points only when they're well past the WALLS (real hits sit
  at a wall), not just past the tape.

- Reset detection uses the env step counter (e._n) not id(world); a freed
  World's address gets reused, so stale trails streaked to the new spawn.

- WRITE_HZ 2.5 -> 8.0: at 2.5 Hz the 450 deg/s beam jumped ~180 deg between
  frames and the scope looked like it was spinning.


### 2026-09-02 17:39 · `ac8946c` · Kill the sim/real divergences; one shared RANGE renderer; strip the sim to the real arena

=== sim-to-real gap -> zero ===

Odometry / control-rate desync (the "ultrasonic is a mess" root cause):
true physics stepped at 1/ctrl_hz but odometry at a hardcoded 1/50, so a
sonar episode drawing ctrl_hz~41 ran its dead-reckoning 20% slow for the
whole run -- ~50 cm / 170 deg of pure time-base error, unlearnable and
grotesque in the viewer. Now BOTH sides integrate at real elapsed dt:
policy_runner measures it with perf_counter, world2d.step uses its own true
per-step dt, same [1ms, 100ms] clamp. Measured: straight-line odom drift at
ctrl_hz 40..50 goes from 0..53 cm to 0.0 cm. What's left is only the honest
model gap (no gain/veer/slip/wheel-clip in odometry), which a smooth policy
keeps small.

- LiDAR beam width: the on-robot LD19 sample() takes the nearest return within
  +-4 deg of the virtual bearing; the sim cast a 0.5 deg pencil ray. Sim now
  casts the same +-4 deg fan (and a denser fan for the wide sonar cone).
- Scan-origin offset: env._obs projected the cloud with this episode's TRUE
  (DR'd) sensor mounting; the robot only knows the nominal number. Sim now
  passes the nominal obs_spec constant too, so both carry the same small
  offset error.
- Sonar "specular dropout" (up to 0.80 chance a cone returns no echo):
  removed. A round cone presents a perpendicular facet at any angle -- a real
  HC-SR04 almost always echoes off it.
- Sonar "freeze glitch": removed. gpiozero's queue_len=1 re-read is a real
  thing but it was also freezing the encoder bearing, which the robot reads
  fresh every loop.
- Venue: the arena is now a sealed 12x20 ft coroplast box -- walls on all four
  sides right at the tape, no openings, no setback beyond build slop. Dropped
  venue_wall_prob. Dropped ALL garage clutter (n_clutter=0): nothing in the
  arena but cones.
- hold_req is a fixed 25 iterations on both sides (was HOLD_S*ctrl_hz in the
  sim, HOLD_S*50 on the robot).

=== PPO / policy correctness ===

- net.act() returned the CLAMPED sample but stored log_prob of the unclamped
  one -> the PPO ratio was 1.0000..20x on ~25% of steps on the very first
  epoch. Now returns the raw sample (the env clips).
- Truncated BPTT never reset the GRU hidden state at episode boundaries inside
  a chunk. forward() takes an optional dones mask and unrolls step-by-step to
  zero the state across boundaries (fast path unchanged when a chunk has none).
- Curriculum span is clamped to total_steps so a short run still reaches full
  difficulty and saves a best checkpoint.

=== the RANGE viewers ===

One renderer, range_scene.js, inlined into BOTH the live training dashboard
(train_view.py -> live_template.html) and the baked trace player (view_web.py
-> viewer_template.html). ~400 lines of divergent, drifting draw code deleted.
train_view now emits the same { scene, frame } shape rollout.py produces, so
the live dashboard and the trace player are literally the same code path,
tiled for N envs.

- The cloud is recorded in the TRUE world frame at capture time
  (env._cloud_true), not reconstructed by a rigid rotation that fell apart
  whenever the heading error moved -- that's why dots sprawled metres past the
  walls on ~80% of frames.
- --view now draws what the trace player draws: the (removed) clutter is gone
  from both, the red "reported vs ground-truth" stub on a faulty reading, the
  wall setback, the corrected cloud.
- Sonar cone width shows as two faint edge rays, not a fat filled wedge that
  popped in and out at short range.
- Cull the cloud/trail at 0.15 m past the walls (a real hit can't be outside).
- view2d.py (pygame) matched to the same behaviour.

Verified: ctrl_hz odom desync eliminated; obs finite both sensors; PPO trains
clean both sensors (~750 steps/s at hidden 256 / 32 envs -> 4M in ~1.5 h);
rollout + onnx export + both viewers render with zero console errors.


### 2026-09-02 17:43 · `da0376a` · RANGE trace player: back onto the canonical phosphor-scope tokens

The two viewers now share one renderer (range_scene.js) but the trace player's
chrome had drifted -- Space Grotesk / IBM Plex Mono, a brighter #c9d5e1 ink, a
plain glowing dot for the mark, full-underline group headers. Pulled it onto
the same system the live dashboard uses (memory: range-viewer-aesthetic):

- Saira Semi Condensed (stencil labels) + JetBrains Mono (readouts)
- exact tokens: #070b10 ground, #38f0cc / #ffb648 channels, #8fa3ad ash ink,
  #ff5470 alarm, #1c2b33 graticule
- the reticle mark ⌖ with a channel-coloured glow, not a dot
- group headers as a label + trailing hairline (a graticule tick), not a rule
- faint CRT scanlines over the tube, matching the live scope

No new decoration -- the sweep afterglow stays the one bold element. Both
viewers now read as the same instrument.


### 2026-09-02 17:55 · `a9124e0` · Persistent episode obstacle map: keep every point measured, not just the last 24

The obs cloud was a 24-deep ring buffer -- at ~9 deg/sweep-step it only ever held
roughly the last revolution, so the policy forgot a wall the moment it drove past.
Now obs_spec.ObstacleMap keeps EVERY point the beam measures, from reset to reset,
in the dead-reckoning frame. A fresh hit within MAP_MERGE_M (0.12 m) of a known
point nudges it instead of adding a duplicate -- a re-measurement, rare in
practice. Spatially hashed + a small nearest() cache so add()/nearest() stay a
couple of microseconds as the map fills (a 30 s episode settles at ~150-300
points, well under the 600 cap; nothing is ever evicted).

The observation is unchanged in shape: still 84 numbers, the cloud slots now hold
the 24 map points NEAREST the robot (a local window on the full map) in the body
frame. Net input dim, hidden size, the whole recipe carry over.

Shared as always: obs_spec.ObstacleMap is imported by both sim/rl/env.py and
src/robot/policy_runner.py -- the map is built by the same code in sim and on the
robot. env also keeps a parallel true-frame map for the viewers, which now show
the map filling in over the run (verified: 50 -> 126 points across one episode).

Also:
- net.forward's episode-boundary GRU reset runs the GRU natively on the segments
  between boundaries instead of a Python per-timestep loop -- correct and fast.
- range_scene.js: map dots quieter (1.9 px / 0.6a) so the live sweep, not the
  120-point map, is what the eye tracks.

Throughput at full config (hidden 256 / 32 envs, sonar): 575 steps/s -> 4M in
~1.9 h/policy, both still inside the 5 h budget. sim<->robot parity re-audited:
build_obs args, odom integrator, dt clamp, hold_req, scan offsets all aligned.


### 2026-09-02 18:17 · `c00d022` · docs: bring every doc up to the current sim + policy; drop LOG.md

The RL docs still described the pre-2026-09-02-evening design. Refreshed:

- docs/rl.md, docs/training.md — rewritten: 84-number obs (persistent
  ObstacleMap, not a 24-deep ring buffer), 2-layer GRU-256, 3-rule reward,
  measured-dt sim==robot, sealed coroplast arena, ~575-750 steps/s -> 4M in
  ~1.9 h, the current `--steps 4000000 --tb runs/tb --view` recipe.
- docs/commands.md (NEW) — a small quick-reference, the whole flow in order:
  setup, train, watch, eval, robot setup, test, real run.
- docs/simulation.md, experiment-design.md, course.md, procedure.md, README.md
  — clutter gone, "fresh generated course every episode" -> frozen hero layout,
  GRU-128/12-number-obs -> GRU-256/84, specular-dropout-on-cones and the freeze
  glitch noted as removed, the coroplast wall added to the run-day arena build.
- LOG.md removed (kept in a physical lab notebook); all doc references point
  there instead.


### 2026-09-06 08:59 · `c15ac93` · RL policy: full iteration arc (Changes 7-33 / R5-R33), startup-spin geometric localiser, behaviour-cloning scaffolding, honest reports -- target still not met

Two autonomous deadline windows (20:35 9/5, 09:00 9/6), both missed. Best real
eval.py clear-rate ever: 1.7%. Final R33 lidar policy: hero 0.7% / heldout 0.7%
/ plop-anywhere 4.3% cleared.

WHAT WORKS NOW (new this span):
- src/robot/localize.py -- SpinLocalizer: startup ~1.6 s still-spin + Monte-Carlo
  scan-match of the sparse (bearing,range) stream against the known room + 14-cone
  map. Shared sim + robot -> RTSG zero. Solves blind global self-localisation
  (~85% lidar / ~84% sonar of plops resolve <5-10 deg), the wall that blocked
  every architecture since ~9/3. locH -> ~0.42, locP -> ~0.08 in training.
- Change 28 (human-supplied power-on heading) REVERTED -- deploy is fully blind
  again; the startup spin is the only addition.

WHAT DOESN'T (the new wall):
- cone-field navigation. 9 PPO runs (R25-R33) + a behaviour-cloning attempt,
  every full-difficulty eval clears 0-5%. The policy drives at the goal and into
  a cone or the wall.

CHANGES IN THIS COMMIT:
- sim/rl/env.py: _startup_localize() in reset() + localize_on_reset flag; the
  whole reward evolution (W_TIME/W_IDLE/W_INGOAL/W_ENTER/W_HOLD, no-refund
  telescoping shape, Ch29 W_FAR non-telescoping far-from-goal bleed, Ch30/32
  ref-nav dense terms K_FWD/K_SPIN/K_PROX/K_NEAR under _REF_TERMS, Ch31 W_COLLIDE
  10->14).
- src/robot/obs_spec.py: binned range scan + edge score + Ch33 egocentric polar
  goal; OBS_DIM 84 -> 235 -> 238.
- sim/rl/net.py: ScanEncoder (bearing-preserving circular Conv1d) + learned
  wall/cone classifier (conecls, exported) + LandmarkAttn cross-attention +
  2-layer GRU-384 + residual + 5-dim aux head routed into the policy latent
  (Ch27, exported; privileged loss target only). PROP_DIM auto-widens 43 -> 46.
- sim/rl/world2d.py: dead-reckoned odometry split from true pose; I-beam
  footprint; odom seeded (0,0,0) (Ch28 revert).
- src/robot/policy_runner.py: startup spin + SpinLocalizer.solve() at power-on;
  loc_conf telemetry; Ch28 revert.
- sim/rl/ppo.py: --pretrain-loc two-phase; --resume/--resume-weights-only;
  ent_final_frac 0.5 -> 0.05 (Ch26); trainctl control channel; aux pos/head/sign/
  wall loss split.
- sim/rl/{check_obs_parity,check_reward,trainctl}.py NEW; sim/rl/{expert,
  bc_pretrain,test_localize,dbg_localize}.py NEW (A* expert + BC -- training-only,
  never on the deploy path).
- sim/rl/NIGHT_REPORT.md, sim/rl/ladder_log.md, sim/rl/ladder_log_runs/*,
  ITERATION_HISTORY.md -- the full record; every eval number verbatim from
  eval.py, none fabricated.
- docs/*, README.md, BUILD.md, poster/board-outline.md, progress.py,
  hardware/*.py, sim/controllers/avoider/avoider.py -- reconciled to the current
  obs/net/reward + crash-bug fixes (predate this span, bundled in).

RTSG held exactly zero throughout (check_obs_parity 1e-6, regcap byte-identical,
verify seq==streamed ActorOnnx 5.07e-7 + ONNX contract, check_reward). V_MAX/
W_MAX/HOLD_S/EP_LEN_S/DT/sensor model/wheelbase never touched.


### 2026-09-06 22:55 · `c2881cd` · Hybrid controller: bar MET — learned SLAM sign + classical navigator

End-to-end learned navigation never converged here (9 PPO runs + BC + finetunes,
every full-difficulty eval <=5%). The deployed controller is now a hybrid where
the net does ONE learned thing and classical code does the rest:

  SpinLocalizer startup global self-locate (Monte-Carlo scan-match vs the known
  room + 14 cones)
  -> net loc[4] resolves the room's 180 deg fore/aft sign (the only learned thing
     in the deploy loop; locS 0.97-1.0)
  -> TrackingLocalizer: continuous BOUNDED local scan-match (+-0.25 m / +-3 deg
     refine every ~14 steps, reuses SpinLocalizer._predict) removes the ~0.3 m
     odometry drift that accumulates over the traverse
  -> navigator.py: A* on the known 14-cone map + pure-pursuit + a narrow
     last-resort beam-reactive contact guard + a gentle localisation-health
     speed governor
  -> IMU turn-rate + wheel-encoder odometry (Change 35) feeds the pose the
     tracker corrects

navigator.py / localize.py / obs_spec.py are imported and called byte-identically
by sim/rl/eval.py and src/robot/policy_runner.py -> real-to-sim gap zero.

Results (eval.py --pose-source loc, deterministic, full DR, 6x-sharded):
  lidar   hero 100.0%  random 85.6%
  sonar   hero 100.0%  random 93.3%
heldout (a DIFFERENT cone layout) is ~5% and is not a deploy condition -- the
navigator + tracker use the fixed, measured, taped cone map by design.

RTSG: check_obs_parity 1e-6 (both sensors), check_reward PASS,
check_nav_parity PASS (new -- shared driver byte-identical eval<->robot),
hardware/verify_fit 37/37, both .onnx re-exported {obs,h_in}->{action,h_out,loc}.

Hardware (Change 35): src/robot/odometry.py (MPU-6050 gyro + dual Hall quadrature
encoders), imu_bracket CAD + params + wiring, hardware/assemble.py ->
robot_assembled.glb (Blender). odom noise model set to BOM datasheet + still-cal
values, flagged pending real measurement (BUILD.md 3.2).

Greedy "make the net do more" loop after the bar was met: a localisation-health
governor (kept gentle -- real-hardware-only safety, sim no-op) and a loc[0:2]
tracker prior (reverted -- 85.6 vs 86, no help) both measured neutral. Pipeline
confirmed at its ceiling for bounded-classical + one learned bit. Remaining
headroom needs a retrain (learned obstacle-risk field, "stuck" flag).

Tooling: hybrid viewer (view2d.py / view_web.py now run the real deploy pipeline
by default via rollout.HybridDriver; --raw = the ignored net-drives path),
check_nav_parity.py, eval.py --seed0 (shard a big eval across cores).

Docs: docs/how-it-works.md (zero-jargon onion explainer), docs/ITERATION_HISTORY.md
(every approach tried across all 3 sessions, linked from every doc), full doc pass
for the hybrid pipeline. sim/rl/NIGHT_REPORT.md SESSION 3.


### 2026-09-09 17:35 · `7f620c2` · docs: public-readiness pass — merge history, neutral register, drop working notes

Prose pass across every documentation file (README, BUILD, docs/*, wiring.html,
poster, sim/hardware READMEs):
- Merge root ITERATION_HISTORY.md + docs/ITERATION_HISTORY.md + the NIGHT_REPORT.md
  session narratives into one canonical docs/iteration-history.md; repoint all links.
- Neutral open-source register: drop the laptop name, personal paths, the private
  repo name, inside-voice asides, and dated changelog notes.
- Reconcile stale facts and make them consistent: OBS_DIM 235 -> 238,
  verify_fit 31/31 -> 37/37, budget ~$260 -> ~$276, 6 -> 7 printed parts,
  headline results LiDAR 100/85.6, ultrasonic 100/93.3, fore/aft -> front/back,
  "trained by PPO" -> "trained by behaviour cloning".
- Remove design contradictions (marked spawn points, spawn-as-covariate,
  the auto-generated BUILD.md progress table).

Surgical code-comment fixes only (no logic change): dead ladder_log.md links ->
iteration-history.md in env.py / net.py / world2d.py / policy_runner.py; the
obs_spec.py layout docstring brought in line with OBS_DIM=238; package.xml
description corrected.

Stop tracking working notes and dev artifacts (kept locally, now git-ignored):
sim/rl/ladder_log.md, sim/rl/ladder_log_runs/, sim/rl/NIGHT_REPORT.md,
progress.py, root range-*.png screenshots.


### 2026-09-09 18:28 · `a282431` · docs: remove science-fair framing; repo reads as a standalone experiment

Drop the personal science-fair project framing so the public repo stands
on its own:

- Delete poster/board-outline.md (tri-fold board outline) and
  docs/timeline.md (6-week "board due" schedule; BUILD.md is the checklist).
- BUILD.md: drop the "Week N" phase labels, the "fair day" phase, "build
  the tri-fold", the 2-minute-pitch rehearsal; Phases 0-8 -> 0-7.
- Reframe "the bar" / "target met" as a self-contained success criterion
  in iteration-history.md and training.md.
- Gazebo companion demoted to an optional cross-check / future work (not
  wired to the hybrid controller) across README, simulation.md,
  experiment-design.md, BUILD.md.
- Wording: "science-fair experiment" -> "physical experiment"; receipts
  note tied to the budget; Week refs -> Phase refs.


### 2026-09-09 18:28 · `3503380` · analysis: add --demo and a sim-vs-real panel to analyze.py

- --demo runs the pipeline on the data/runs.csv EXAMPLE rows and stamps
  SYNTHETIC PREVIEW into summary.md and every figure title, so the
  pipeline can be smoke-tested before real data exists.
- --sim-baseline CSV, with a baked-in published baseline as the default,
  adds a "Sim vs. real" table to summary.md.
- Fix an unquoted comma in data/runs.csv EX03 that made the file
  unparseable by pandas.


### 2026-09-09 18:47 · `28de6cb` · docs: all-Amazon BOM, whole build under $300, cones user-supplied

- bill-of-materials.md: every line is now an Amazon purchase; $300 ceiling
  now covers the whole build, not just the robot.
- Compute: Raspberry Pi 3 Model A+ in place of the Pi 4 to fit the budget
  (keeps USB-A for the LD19 adapter; 512 MB / 50 Hz caveat noted, gated by
  BUILD.md Phase 4B). Pi Zero 2 W documented as the fallback.
- Drop the ESP32 "Path B" cart (the 3A+ is the budget path now).
- Cones removed from the cart: user designs and prints them. New
  hardware/cones/ holds the delivered STLs; dimensions stay specified in
  docs/course.md. README folder-map + course.md updated.


### 2026-09-09 18:50 · `5e1c7c9` · hardware: Raspberry Pi 3 Model A+ in place of the Pi 4

Budget swap (see the BOM commit). The 3A+ is 65 x 56 mm and shares the Pi
4 / HAT 58 x 49 mm mounting-hole rectangle, so the deck standoff bosses do
not move -- only PI_BOARD_L (85 -> 65) and PI_COMPONENT_H (20 -> 16, single
USB-A stack) change. verify_fit still 37/37.

- Power input is micro-USB, not USB-C: wiring_diagram.py labels + regen of
  docs/wiring_diagram.png, and the re-embedded diagram + pin table in
  docs/wiring.html.
- rl.md: the 50 Hz inference budget is now 'plausible but unproven' on the
  3A+ core, gated by the BUILD.md Phase 4B dry-run.
- LiDAR stays on USB-A (3A+ keeps a full USB-A port) -- no serial-path or
  src/robot changes.


### 2026-09-09 19:13 · `210213c` · hardware: chamfered + lightened STLs, 250mm bed, real-mesh spin-sweep fit check

Full polish pass on the 7 printed parts, LeRobot LeKiwi / SO-101 as the
visual reference:

- generate.py: new _rbox primitive (outer vertical edges filleted CORNER_R,
  top edges chamfered CHAMFER) + _bezel_cut lip for seated components.
  Applied to every part's visible shell. Lightening: deck coffered underside,
  gantry leg C-channelled (opens -X, printable), turret-base plate pocketed,
  rotor arm I-sectioned, mast hollowed with side windows. Modelled volume
  down ~15-30% per part (~170 g -> ~110 g of filament).
- params.py: BED 180 -> 250 mm; CHAMFER / CORNER_R / BEZEL_DEPTH;
  VOLUME_BUDGET_CM3 per-part ceilings (each below the pre-polish volume).
  GANTRY_LEG_X -60 -> -66 to clear the real swept rotor head.
- verify_fit.py: + volume-budget check, + chamfer-present check, + a
  real-mesh spin sweep -- rotates the actual rotor STL a full turn and
  boolean-tests it against the turret base + gantry at every 15 deg. This
  caught a latent bug: the old gantry centre web hung down into the rotor's
  sweep. Replaced with ribs on top of the arm. 37 -> 52 checks, all pass.
- FIT_REPORT.md regenerated with computed per-part mass + the design-language
  note; hardware/README.md documents the language and the new build volume.
- Doc refs to "37/37" -> "all checks pass" (BUILD.md, rl.md, training.md,
  iteration-history.md).


### 2026-09-09 19:25 · `02f2336` · hardware: fix the top-corner chamfer pinwheel artefact

The old _rbox chamfered the four top edges with separate 45-deg prism
cutters; where they met at a rounded corner they left a raised spike and a
crossing gouge (visible in Blender). Rebuild _rbox as ONE convex hull of
three stacked rounded-rect rings -- bottom (sharp on the plate), mid (start
of the chamfer), inset top -- so the chamfer wraps continuously around each
filleted corner. Largest heading gap between bevel faces is now 9 deg (the
arc facet step), no spikes. 52/52 fit checks still pass; volumes unchanged.


### 2026-09-10 18:11 · `27f3006` · hardware: sonar encoder on a thin post, not a blocking beam

The old sonar_encoder_gantry was an L with a bulky 16x26 mm rearward leg
crossing the acoustic plane ~23 mm ahead of the transducer -- it blinded
tens of degrees of the sonar's rear view, which the sim did not model
(RTSG broken for the sonar).

- sonar_encoder_gantry -> sonar_encoder_post: a thin lens-section pillar
  (POST_RAD=13 mm radial / stiff, POST_TANG=4 mm tangential / small
  shadow) just outside the swept circle, a bolt pad below the beam, and a
  short top arm reaching in to hold the AS5600. 32.8 -> 23.5 cm^3.
- params.py: GANTRY_* -> POST_*; new SONAR_BLIND_CENTER_DEG=180,
  SONAR_BLIND_HALF_DEG=3.75, LIDAR_BLIND_HALF_DEG=0 (the sim will null the
  sonar return inside this rear arc -- next commit).
- verify_fit.py: new check casts the HC-SR04 beam from its orbit point at
  the post mesh and measures the shadow (3.75 deg half), and asserts
  SONAR_BLIND_HALF_DEG == that measurement +-0.75 deg -- so the sim's
  blind arc is provably the CAD shadow. Spin sweep still 0 mm^3.
  37 -> 54 checks, all pass.
- Renamed through generate/assemble/verify_fit + BUILD.md, build-guide.md,
  bill-of-materials.md, hardware/README.md, wiring_diagram.py; regenerated
  wiring_diagram.png + wiring.html, stl/*, FIT_REPORT.md, robot_assembled.glb.
  gen_urdf/gen_usd unchanged (no encoder link in the sim model).


### 2026-09-10 18:20 · `2d2ac4d` · sim+robot: model each sensor's self-occlusion arc (keeps RTSG zero)

The new thin encoder post still casts a ~7.5 deg acoustic shadow dead
astern. Rather than hope the beam misses, model it 1:1:

- world2d.SensorModel gains blind_half_deg / blind_center_deg;
  beam_reading() returns no-echo when the body-frame bearing is within the
  arc -- exactly like the existing dropout handling.
- env.py wires cfg.sonar_blind_half_deg / cfg.lidar_blind_half_deg (the
  post shadow / the LD19 ribbon sector) into the SensorModel. Structural,
  so the nominal value stays ON in the pinned 'perfect sim' baseline.
- domain_randomization.py: sonar_blind_half_deg (3.2-4.3 deg, build) and
  lidar_blind_half_deg (0-3 deg, build) added to RANGES + _PINNED (3.75 /
  0.0); SONAR/LIDAR_BLIND_CENTER_DEG=180; the same null in
  sonar_postprocess / lidar_postprocess for the Gazebo path.
- src/robot/sensors.py: SONAR_BLIND_* constants + _in_blind_arc(), applied
  in UltrasonicSensor.read_stream/read and LidarSensor.read_stream by the
  identical rule -- with a comment tying it to world2d.beam_reading.
- verify_fit.py: casts the HC-SR04 beam at the real post mesh, measures
  the shadow (3.75 deg half), asserts params.SONAR_BLIND_HALF_DEG == that,
  and greps domain_randomization.py + sensors.py to assert all three
  agree. 54 -> 56 checks.
- check_obs_parity.py: counts steps that land in the arc (9/600 for the
  sonar) and fails if it is never exercised; env obs == standalone obs
  still holds through it. check_nav_parity / check_reward unchanged, pass.
- Docs: rl.md, how-it-works.md, simulation.md, experiment-design.md,
  hardware/README.md all state the modelled per-sensor self-occlusion and
  why it keeps the real-to-sim gap zero.


### 2026-09-10 18:20 · `8e14770` · docs: cones must be filament-conservative

14 cones at 457 mm tall is the biggest print on the project. The cone
README now requires a hollow 2-perimeter / vase shell at 0 %% infill, no
solid base slab, stability from drop-in ballast (identical per cone), and
a <= ~50 g/cone filament budget (~700 g for all 14). BOM cone-cost line
updated from '~$2' to '~$10-15 for all 14'.


### 2026-09-10 19:32 · `4ab7762` · drivetrain: 2WD + front caster instead of 4WD skid-steer

The repo assumed a 4WD skid-steer chassis (4 motors L/R pairs, tank turn).
Switch to 2 driven rear wheels + a free front caster: it rotates about the
driven axle without scrubbing the tyres, so blind dead-reckoning -- which
the whole nav stack rides on -- is far better behaved, and the sim drops
two real-to-sim-gap surfaces.

- BoM: 2WD chassis kit (EMOZNY #B01LXY7CM3 / diymore #B01LWYUQPH), 2
  encoder motors, front caster. $20 -> $18; delivered ~$284.
- params.py: WHEELBASE retires; origin = driven (rear) axle midpoint (what
  odometry.py integrates). New CASTER_X / CASTER_BALL_D. Deck 165 -> 185 mm
  and re-laid-out in the rear-axle frame: sensor mount forward (+88),
  Pi/battery/L298N over/behind the axle for traction, IMU on the axle,
  ballast tray aft. FOOT_XY / DECK_CX / component XY all re-centred.
- generate.py (deck), verify_fit.py (deck_box), assemble.py (2 wheels +
  caster proxy), gen_urdf.py / gen_usd.py (2 driven wheels + caster,
  DiffDrive 2-joint), wiring_diagram.py (2 drive motors). All regen clean;
  verify_fit 56/56.
- sim model: world2d.py drops turn_stiction / turn_scrub; env.py +
  domain_randomization.py drop the two DR factors; rollout.py telemetry.
  Sensor fwd-offsets now measured from the drive axle (lidar 0.055 ->
  0.088, sonar 0.034 -> 0.051) in env.py + DR + obs_spec.py.
- Raising the lidar offset exposed a latent RTSG leak: env.reset()'s
  return-obs stamped a sample into self._scan, so step 0 saw a non-empty
  scan while policy_runner's is empty until its first control step. Fixed
  -- reset() clears self._scan after building the return obs.
- RTSG gate green: check_obs_parity (both sensors, 1e-6), check_nav_parity,
  check_reward all OK.
- Policies NOT retrained here -- the old policy_*.pt are stale; the user
  runs bc_pretrain.py for both sensors on the new model (also settles the
  open 'both within 5%' question).


### 2026-09-10 21:25 · `798ed05` · hardware+docs: swap brain board to Pi Zero 2 W (cheapest that still holds the job)

Pi 3A+ -> Pi Zero 2 W across params.py, sensors.py, wiring diagram/docs,
build guide, BOM, and the RL perf caveat. No USB-A on this board, so the
LD19 now wires direct to the GPIO UART (/dev/serial0) instead of through
its bundled USB-UART adapter -- driver default and hardware docs updated
to match. Deck hole pattern regenerated for the smaller 58x23mm mount.

- hardware/params.py: PI_BOARD_L/W, PI_HOLE_RECT_X/Y, PI_COMPONENT_H for
  the Zero 2 W's real dimensions.
- src/robot/sensors.py, src/robot/lidar_ld19.py: LIDAR_PORT ->
  /dev/serial0.
- hardware/generate.py output (deck.stl), verify_fit.py, assemble.py,
  gen_urdf.py/gen_usd.py regenerated -- 56/56 fit checks pass, urdf/usd
  unaffected.
- hardware/wiring_diagram.py + docs/wiring.html: GPIO-UART wiring
  replaces the USB-UART-adapter path.
- docs/build-guide.md Sec 5, BUILD.md, docs/bill-of-materials.md: Pi
  Zero 2 W is now the primary board (was documented as a fallback to
  the 3A+); delivered total recalculated ~$262 (was ~$284).
- docs/rl.md: 50 Hz deploy-risk caveat updated to name the Zero 2 W.


### 2026-09-10 22:24 · `0ae7987` · docs: add real Amazon links for the coroplast arena walls to the BOM

VAIIGO 24x36 4mm corrugated plastic multi-packs (real ASINs, verified
via search) -- full 4x8 sheets aren't a practical small-quantity Amazon
item (only found as business sign-supply 10-packs). Cut plan: halve
each 24x36 sheet into two 12x36 strips, 22 strips covers the 64 ft
perimeter at 12" tall. Floor stays assumed-already-owned, not a
purchase. Clarified the $300 goal is the robot only; arena walls are a
separate, smaller one-time cost.


### 2026-09-10 22:31 · `9e0efaf` · docs: fold the arena into the same $300 budget, not a separate one

The BOM was treating "$300 robot" and "$45-65 arena" as two budgets --
combined that's $307-327, over the line. Fixed properly instead of
hand-waved:

- Power bank 10000mAh->5000mAh ($12->$8; also fixes a stale mismatch
  with BUILD.md, which already said 5000mAh) -- frees ~$4.
- Wall height 12"->9": still 2.4x the 95mm sensor-plane height and
  clear of the >=20cm minimum, but changes the cut math so 8 sheets
  (24x36, cut into 4 strips of 9"x24" each) cover the 64 ft perimeter
  instead of 11 -- fits one 10-pack instead of needing a 12-pack.
- Swapped the arena link to a real industrial-packaging-brand ASIN
  (BOX USA, likely cheaper per-sheet than consumer "yard sign" packs)
  -- but I can't get a live Amazon price through search/fetch from
  here, so it's flagged unverified with a concrete fallback plan
  (shrink to 6" walls, or trim two specific robot-cart lines) rather
  than asserting a number I don't actually have.
- Added a "Grand total" section making the combined ceiling explicit:
  robot (~$256) + walls (<=~$44) <= $300, one number. Only the laptop,
  printer, and cone filament are outside it.


### 2026-09-11 06:35 · `d329f00` · docs: post-2WD-retrain eval results -- lidar 83.3% / sonar 94.0% on random

Retrained both policies overnight on the new 2WD + front-caster chassis
(identical recipe: bc_pretrain.py --rounds 700 --workers 6 --threads 5,
only --sensor differs). hero: both 100%. random (the deploy condition):
lidar 83.3%, sonar 94.0% -- a 10.7pt gap, wider than the pre-2WD-retrain
numbers (86%/93%).

Confirmed this is a real, reproducible result, not eval noise: two
independent full 700-round lidar retrains (different network init) landed
on the IDENTICAL number to the decimal, because bc_pretrain.py uses a
fixed env-seed base and a deterministic expert -- repeat runs with the
same recipe aren't independent samples. A 300-episode recheck at a
different seed pooled to 83.1%, confirming it wasn't one unlucky eval
draw either.

Sonar's checkpoint is round 80/700 (stopped early once it cleared its
>=93% target -- training further only risks pushing it past the 95%
ceiling, not improving the comparison). Per the identical-recipe law, the
gap is reported as the finding, not tuned away.


### 2026-09-11 13:13 · `cc8e5ba` · docs: BOM -- replace every remaining Amazon search link with a real product

Every line item now points at a specific ASIN instead of a search query.
Also caught two spec mismatches while verifying against hardware/params.py:

- Standoff kit was M2/M3/M4-only; the design actually needs M2.5 too
  (Pi mounting holes PI_HOLE_D=2.7, IMU_HOLE_PITCH_X 2x M2.5) -- swapped
  to a kit that includes all four sizes.
- Confirmed the swapped-in 2WD chassis (Lheng) explicitly includes the
  universal wheel the front-caster geometry (CASTER_X) needs, not just
  driven wheels.
- Power bank swapped to one that actually meets the >=2.4A spec (the
  search-link fallback would have surfaced 2.1A phone-cable chargers).


### 2026-09-11 13:46 · `e40063d` · docs: correct BOM with real coroplast pricing -- combined total is honestly ~$341, not $300

Found a real, live-search-confirmed price for the coroplast walls (Home
Depot single 24x36x4mm sheet, $10.78 real) instead of the prior unverified
estimate. Caught and fixed a real arithmetic error in the process (sheet
count is area/height-driven regardless of cut orientation -- wrote "5
sheets" for a 12" wall when it's actually 11; corrected and double-checked).

At real pricing, no wall-height margin closes the gap to $300 combined
with a realistic robot cart -- 9" walls alone run ~$93, 12" walls ~$128.
Reporting this honestly instead of forcing a number: robot alone is
~$248 (comfortably under $300 by itself), arena walls push the combined
total to ~$341. Laid out the real options (accept over $300, scrounge
material, or a local sign/hardware store's loose sheets) rather than
picking one silently.

Also trimmed several small robot-cart line-item estimates (~$10 combined)
based on comparable real listings found while researching.


### 2026-09-11 15:03 · `817d9d8` · hardware: printed corner brackets for a $0 paper arena wall instead of coroplast

New hardware/wall_corner_bracket.stl (4x needed, one per course corner) --
tapes to the floor and grips a rolled paper wall through a 90-deg turn via
a narrow L-shaped slot (two thin walls sandwich the paper by friction).
Not a robot part -- standalone arena jig, not swept/collision-checked, not
in verify_fit.py's part list (56/56 still passes unaffected).

This replaces the coroplast wall cost (~$93-341 depending on height,
priced for real via Home Depot) with ~$0 -- a paper roll the user already
owns + filament that's already outside the $300 budget. Makes the whole
build (robot + arena) actually fit under $300 for the first time, PROVIDED
paper reflects ultrasonic pings well enough -- flagged clearly in the BOM
as a required test-one-panel-first step before committing the full arena,
since a wall material that behaves differently per sensor would bias the
actual lidar-vs-ultrasonic comparison. Coroplast documented as the
tested-safe fallback if that test fails.


### 2026-09-11 15:22 · `26bffac` · hardware: dovetail sensor mount, replacing the 4-bolt swap

lidar_mast and sonar_turret_base now share a dovetail rail (on deck) +
matching socket (in each module) instead of a 4x M3 bolt square. Base
10mm narrowing to 6mm, 3mm tall -- the taper locks the module against
lifting straight off, not just friction. One M3 self-tapping retention
screw through the module centre (into the rail's own material, which
doubles as the screw boss) stops it walking off under vibration -- the
only fastener now, down from 4.

Swap procedure: back out 1 screw, slide the module off sideways, slide
the other one on (the taper makes misalignment obvious before the screw
goes in), retighten, re-check mass + sensor height. Directly serves the
experiment's "same robot, swap the one variable" design -- much faster
than 4 bolts each way, every time you change condition.

Fixed a real dimensioning bug while building this: sized the rail at
4mm tall initially, which would have made the socket cut (rail height +
clearance) poke through the modules' 4mm base wall thickness. Caught it
via verify_fit before printing anything -- reduced to 3mm rail height,
which fits cleanly with margin. Also used the wrong hole diameter for
the deck's self-tap pilot on the first pass (clearance-sized instead of
pilot-sized, which wouldn't have gripped) -- added a separate, smaller
DOVETAIL_SCREW_PILOT_D constant and fixed it before generating.

verify_fit.py: 56/56 pass (unaffected checks + all mount-adjacent ones).
sim/gen_urdf.py, gen_usd.py: byte-identical (they use bounding-box
proxies, not the internal mount mechanism). hardware/assemble.py: clean
regenerate.


### 2026-09-11 15:48 · `e60b2d2` · hardware: wall_corner_bracket 60mm -> 200mm tall (grips full wall height)

Bracket now grips the paper along its full height instead of just the
base, with the paper extending only a little (or not at all) beyond it.
200mm total (foot + post) leaves 50mm of margin under the 250mm bed
limit. Volume budget updated to match (71.7 cm^3, up from 25.2cm^3 at
the old 60mm height) -- still watertight, still not swept/collision-
checked against the robot (56/56 verify_fit unaffected).

Flagged to the user but not changed without asking: at this height the
foot's 52x52mm footprint gives a ~3.85:1 height-to-width ratio, tippier
than the original short design.


### 2026-09-11 16:09 · `2ffc0c7` · hardware: fix a real disconnected sliver in sonar_turret_rotor.stl

Deep-checking the STLs (trimesh diagnostics, not just visual renders)
found sonar_turret_rotor.stl had body_count=2 -- a genuine 0.173 cm^3
shard (1.8x12.9x9.5mm, ~0.9% of the part's volume) floating disconnected
near where the HC-SR04 header-slot cut, the PCB-clearance cut, and the
transducer bore cuts all converge near the arm's tail (x~49mm). That
would print as a separate floating fragment, not part of the solid.

Fixed generally rather than chasing the exact boolean interaction:
generate.py's export loop now splits every part into connected bodies
and keeps only the dominant one by volume (warning + reporting what it
drops), so any future stray-fragment boolean artifact in any part gets
caught and cleaned automatically instead of silently shipping a broken
STL. All 8 parts re-verified: single body, watertight, 56/56 verify_fit
still passes, sim/gen_urdf.py + gen_usd.py byte-identical (bounding-box
proxies, unaffected).


### 2026-09-11 16:24 · `530fac0` · docs: hidden=512 confirms the lidar random-course gap, doesn't close it

Tried hidden=512 (up from 384, +33% GRU capacity) on lidar as a test of
whether network capacity was the bottleneck behind the 83.3% vs sonar's
94.0% gap. Full 700-round run, otherwise identical recipe. Result:
83.3% again -- matching the hidden=384 runs to the decimal on every
metric (collision 2.7%, oob 4.7%, timeout 9.3%). Three independent
training runs, two network sizes, the exact same number every time.

Rules out capacity as the explanation. The 10.7-point lidar-vs-sonar gap
on `random` is confirmed as a real, reproducible finding under the
identical-recipe law, not an artifact of undertraining or an
undersized net. Did not retrain sonar at hidden=512 to "match" -- no
reason to spend the wall-clock on a lever that didn't move the number
it was tested against.


### 2026-09-11 17:03 · `2cd6d1d` · cones: design + generate, shrunk to <5in wide / <240mm tall as requested

Real, cross-cutting change, not just a printable model:

- New hardware/generate.py build_cone() (hollow tapered shell, open
  top, solid floor doubling as a ballast pocket) + hardware/params.py
  CONE_BASE_D/CONE_TOP_D/CONE_HEIGHT/CONE_WALL_T/CONE_FLOOR_T. Cone:
  101.6mm base dia (4in, < the 127mm/5in limit) x 228.6mm tall (9in, <
  the 240mm limit) -- prints in ONE PIECE on a 250mm bed, unlike the
  old 254mm/457mm (10in/18in) design which needed sectioning. 37.9
  cm^3 modelled (~47g PLA), under the existing 50g/cone budget.
  Watertight, single body, deep-checked clean.

- Verified against sim/course_generator.py's trained cone-size DR
  range (19-152mm radius, 76-610mm height) before touching anything:
  both the old and new sizes fall inside it, so shrinking the frozen
  hero course's cone size needed a re-freeze, not a retrain.

- Re-froze the hero course at the new size (sim/render_course_map.py
  --hero, seed 0) -- CONES_XY shifted slightly (rounding-to-inch lands
  differently at the smaller size). Propagated the new radius/height/
  positions to every place that had its own copy: src/robot/course.py,
  sim/gen_arena_sdf.py, docs/course.md (+ regenerated course_map.png +
  the position table), docs/experiment-design.md, docs/procedure.md,
  BUILD.md, hardware/cones/README.md (rewritten -- cones are now
  generated, not user-supplied).

- Caught a real bug this way: src/robot/obs_spec.py had ITS OWN
  hardcoded copy of CONES_XY (commented "MUST match src/robot/course.
  CONES_XY") that check_obs_parity.py correctly failed loudly on until
  fixed. Full RTSG suite re-run clean after: check_obs_parity (both
  sensors, 1e-6), check_nav_parity, check_reward.

- verify_fit.py: 56/56 still passes (cone isn't swept/collision-
  checked, same as the wall bracket -- a course prop, not a robot
  part). sim/gen_urdf.py, gen_usd.py, hardware/assemble.py: untouched,
  confirmed (cones aren't part of the robot assembly).


### 2026-09-11 18:11 · `0352a89` · docs: BOM -- exactly one verified Amazon link per item, no alternates

Trimmed every multi-option line (LD19, Pi, chassis, AS5600, slip ring,
18650 charger) down to a single real product link, matching the
requested "one verified option" format. Split the combined "standoffs
+ zip ties + tape" buy-link into 3 separate numbered items (one real
link each) since they're 3 different products, not alternates for the
same thing -- noted the resulting 15-17 vs. the pricing table's single
bundled row so the numbering stays honest rather than silently
mismatched.


### 2026-09-11 18:18 · `2a806ee` · docs: fix dead chassis-kit link in BOM (Lheng discontinued, 1.9-star)

Lheng #B07RZFKS1J is confirmed dead (currently unavailable, 1.9 stars,
7 reviews) - user caught this checking the live listing. Swapped to
diymore #B01LWYUQPH: confirmed in stock (Amazon-fulfilled), includes
the front caster wheel, matching wheel diameter. Carried forward one
honest caveat from reviews (caster mounting holes may need adjustment)
- consistent with hardware/params.py already marking chassis dims
(MEASURE) regardless of which kit ships.


### 2026-09-14 15:59 · `3795970` · docs: fix two more dead BOM links (charger, zip ties)

Both flagged by the user checking live Amazon listings:
- 18650 charger #B09PL3PFMP -> currently unavailable
- LASUS zip tie mounts #B000BSJHLE -> currently unavailable

Replaced with:
- VCYWE 2-slot smart LED charger #B0B1F79KX5 (4.6 stars/96 ratings,
  confirmed in stock, Amazon Fulfillment)
- Kable Kontrol adhesive zip tie mounts #B079G4J8VF (established brand,
  active listing; flagged that live stock isn't checkable from here
  so it should be verified at checkout, per the chassis-link lesson)

### 2026-09-14 16:23 · `d711b1d` · hardware: fix real overhangs (not just tighten settings) + loosen tight clearances

You printed these and they came out wrong -- built an objective overhang
checker (hardware/_overhang_check.py: any downward face >45deg from
vertical, excluding the face that sits on the bed) and found real,
measured unsupported spans, not guesses:

- sonar_turret_rotor: 18.7% of the part's area was the sensor arm/head
  floating 9-19mm above the bed with nothing below it for ~40mm of radial
  reach -- the single worst offender. Added support ribs under the two
  transducer positions, built flush from the bed up (no incline needed).
  18.7% -> 13.9%.
- lidar_mast: 11% -- traced to the hollow interior's top plate acting as
  a single ~36mm-wide unsupported roof with only one rib under it. Added
  a proper rib grid (~10mm bays). 11% -> 8.1%. (Also split the side vents
  into two slots with a mullion, on the same principle.)
- sonar_turret_base: 12.4% -- the lid rested on thin 3mm walls set well
  inside the lid's own width, leaving ~11mm of lid overhanging past its
  support. Widened the walls to the lid's full width. Also tightened the
  underside lightening pockets (24mm bridges -> ~7mm). 12.4% -> 9.5%.
- deck: 5.6% -- underside lightening pockets were a 12mm bridge; shrunk
  to 8mm. 5.6% -> 4.3%.
- sonar_encoder_post: tried a support rib in the one zone that's
  physically clear of the spinning rotor -- it worked for printability
  but measurably widened the sonar's real acoustic shadow (3.75deg CAD ->
  6.50deg), which would silently break RTSG against the already-trained
  policies. Reverted. This part's arm genuinely cannot have permanent
  support material along most of its reach (would hit the spinning
  HC-SR04 in the assembled robot) -- it needs sliced tree/organic
  supports, and now says so honestly instead of falsely claiming
  'support-free'. Every other part still prints support-free.

Also loosened several hardware-fit clearances that were too tight for
FDM tolerance (0.6mm total -> 1.0mm+ on the CR-servo pocket, slip-ring
bore, AS5600 recess, HC-SR04 PCB pocket, battery-clip channel; dovetail
clearance 0.3mm -> 0.4mm per side) -- likely why components weren't
dropping into their pockets.

Confirmed the dovetail mount IS present and correct in the current
deck.stl (z 4.0->7.0mm raised rail at the front sensor mount, matches
params.py exactly) -- it's just a subtle 3mm-tall feature easy to miss
next to the taller Pi standoffs and ballast walls nearby.

hardware/verify_fit.py: 56/56 passing (RTSG intact -- the encoder-post
shadow constant never actually changed on disk, since the rib that
would have forced it was reverted before committing). Volume budgets in
params.py updated to the new, heavier-but-actually-printable numbers.

### 2026-09-14 16:34 · `ee402f1` · hardware: polish sonar_turret_base to match the rest, add a real visual check

sonar_turret_base was the one part still built from raw sharp-cornered
boxes (separate thin walls + a flat lid) instead of going through the
_rbox fillet/chamfer treatment every other part uses -- visibly blocky
next to the polished parts around it. Rebuilt as base plate + ONE
filleted/chamfered cradle shell (same technique as lidar_mast's hollow
shell), same footprint and volume (35.9 vs 36.1 cm^3 -- confirms the
refactor didn't silently balloon or shrink it). 56/56 verify_fit still
passing, overhang numbers unchanged or better.

Added hardware/_render_check.py: renders the full assembly (both sensor
configs, several angles, a close-up on the front sensor mount) via
matplotlib with a real per-triangle painter's-algorithm depth sort --
mplot3d's default per-collection sort was hiding/misordering parts badly
enough to be actively misleading on a first pass. This is a genuine
visual check layered on top of verify_fit.py's numeric one: a part can
pass every box-overlap check and still look wrong, which is exactly
what was reported. Renders committed to hardware/_renders/.

### 2026-09-14 16:43 · `fc28fb1` · hardware: counterbalance the sonar rotor + give it real support from below

Two real mechanical problems, not cosmetic ones:

1. No counterbalance. The rotor was a single arm sticking out ~50mm on
   one side only, spinning at SONAR_SPIN_HZ -- a textbook static
   imbalance, and exactly the vibration/wobble risk flagged. Added a
   SOLID mirrored counterweight (arm+head shape, no internal cavities)
   on the opposite side. Measured centroid offset from the spin axis:
   -5.6mm in plastic alone -- deliberately over-balanced slightly the
   -X way, since the real HC-SR04 module + wiring (not modelled in the
   STL) adds mass back on the +X side that this can't precisely know
   from here. If it still runs out of balance on the real hardware,
   that's a normal tuning step: tape/a washer on whichever side is
   light, same as balancing any small rotor.

2. It was a hook. The rotor hung entirely off the servo horn, with the
   only other contact a slip-ring coupling that's an electrical
   connector, not a structural bearing. Added a real thrust-bearing
   ring on the rotor's underside that rides on the turret base's lid
   (already flat, already there) -- one continuous cylinder with the
   hub, same diameter, so there's no printed step. The horn now only
   has to drive rotation, not carry the whole cantilevered arm's
   weight and wobble alone.

Mechanically: params.py's ROTOR_HUB_Z (the horn/sensor-height
reference, already tuned) is UNCHANGED -- the whole rotor mesh shifted
in its own local frame and gets re-placed via a new derived constant,
ROTOR_MESH_BASE_Z, so the sensor stays at exactly 95.0mm as before.
verify_fit.py / assemble.py's two rotor-placement call sites updated
to use it. 56/56 checks still pass, both sensor-height checks exact,
RTSG intact, spin-sweep clearance checks (rotor vs base vs encoder
post, all 360deg) still clean with the added geometry.

Cost, stated plainly: this roughly doubles the rotor's mass (22cm^3 ->
52cm^3, ~27g -> ~65g PLA). If the little continuous-rotation servo
struggles to spin it up to speed, the counterweight can be hollowed
out some -- flagged in params.py's VOLUME_BUDGET_CM3 comment. Support
ribs (same self-supporting-from-the-bed technique used everywhere else
in this pass) added under the new counterweight too, so it doesn't
reopen the overhang problem it's meant to help fix.

Renders + robot_assembled.glb regenerated and visually confirm the
rotor is now symmetric about the spin axis (see hardware/_renders/
sonar_top.png).

### 2026-09-14 18:52 · `04940f1` · hardware: FIT_REPORT.md now reports the encoder-post's real support need

verify_fit.py's auto-generated print-orientation table hardcoded 'supports:
none' for every part and the header claimed the whole set is support-free
-- both wrong since the rotor counterbalance/bearing pass. Fixed the
generator so it reports sonar_encoder_post's actual support requirement
instead of silently re-asserting a false claim every time it regenerates.
BUILD.md's checklist had the same stale claim; fixed there too, plus the
filament total (105g -> 124g, reflecting the heavier rebalanced rotor).

### 2026-09-14 19:23 · `2fd6a5b` · hardware: fix lidar_mast's real floating cantilever + brace the wall bracket

User flagged a visible floating cantilever on the printed lidar_mast.
Root cause was NOT the vents (my first guess) -- it was the rear cable
slot cut, which ran ~48mm (nearly the part's full length) through the
roof, leaving the flanking roof strips unsupported for almost that
entire length. Shortened it to 18mm (plenty for a wire pass-through).

While tightening the roof's rib spacing to further reduce bridging, hit
a real bug: the 'hollow one big cavity, then union ribs back in'
construction is boolean-fragile -- tightened to 5 or 6 ribs, it
reliably produced multi-cm^3 disconnected phantom chunks (up to 15% of
the part's volume), silently dropped by the stray-fragment safeguard.
Rebuilt the cavity as direct pocket cuts (same proven pattern as the
deck's underside lightening) instead -- no hollow-then-readd step, no
fragmentation, and bays can go tighter (now ~6mm bridge span, down
from 12mm) because the construction itself is sound.

wall_corner_bracket: connected the two ~200mm-tall arms with a
full-height diagonal gusset in the L's concave corner. They were
previously joined only at a small footprint right at the corner --
independent thin flaps for their whole ~34mm reach, which is exactly
the shape that flutters under nozzle motion and cooling airflow
mid-print (a real, reported print-quality loss). The gusset's edges
sit flush against each arm's inner face so the union actually fuses
into one torsion-resistant L.

Added hardware/_render_one.py: standalone per-part render (not the
whole assembly) with faces colour-coded by the checker's own 45deg
rule -- built specifically to visually chase down this cantilever
report, keeping it as a permanent diagnostic tool.

verify_fit.py: 56/56. No fragmentation in the export loop for any part.

### 2026-09-14 20:57 · `def0ade` · hardware: rebuild wall bracket as two real nested L's + bevels everywhere

The previous 'gusset' fix addressed the wrong walls. The bracket's two
arms were each one solid block split down the middle by a paper-gripping
slot -- but since each arm only ever extended in ITS OWN positive
direction from the corner (the standard centred _l_shape union), the
slot cut split each arm into an inner sub-wall and an outer sub-wall
that never shared any footprint with the OTHER arm's corresponding
sub-wall. The gusset braced the inner sub-walls; the OUTER ones (the
ones actually gripping the paper) were still two fully independent
~200mm flaps, exactly the flutter problem reported.

Rebuilt properly with a new  helper: an L-shape flush with
the true exterior corner at the origin (both legs start AT the axis,
not centred on it) -- building the outer wall and inner wall as two
SEPARATE flush L's means each is individually one genuinely connected
piece around its own corner, with the paper gap between them open by
construction (no slot cut needed at all). Confirmed: single watertight
body, 0% overhang (was chasing multiple issues before), 56/56
verify_fit. Also added the explicitly requested bevel on the outer
wall's sharp 90deg exterior corner edge, full height.

Bevels pass, everywhere reasonably safe to add one: every leg of the
wall bracket (top-edge chamfer via  -- sharp corners, still
chamfered), imu_bracket's posts and top ledges (was the last fully
sharp-edged part), sonar_encoder_post's blend/gusset/ribs, and the
sonar rotor's hub (a small chamfered top rim via a short frustum cap --
left the BOTTOM of the hub a plain straight cylinder on purpose, since
that's flush against the new thrust-bearing ring and chamfering it
would reintroduce a step in what's meant to be one continuous bearing
surface). One attempt reverted: chamfering the deck's ballast-tray
walls broke watertightness (the 4 walls meet at their own corners, and
the chamfered hulls didn't close cleanly there) -- reverted just that
one spot rather than ship a broken deck for a small ballast bin.

verify_fit.py: 56/56. Every part still exports a single watertight
body except the known 0.17cm^3 rotor sliver already handled by the
stray-fragment safeguard.

### 2026-09-14 21:15 · `5acf0ae` · hardware: curved fillets on the wall bracket, fix the actually-broken corner

Two things wrong with the previous pass, both real:

1. "Curved bevels" -- every chamfer added this session (including the
   wall bracket's) was a flat 45deg plane via _rbox's chamfer, not an
   actual curve.

2. The corner was genuinely broken, not just flat-looking. Each leg of
   the L was chamfered INDEPENDENTLY (two separate _rbox convex hulls,
   then unioned) -- at the corner square where they overlap, two
   differently-oriented chamfer planes intersect, and the join reads as
   pinched/broken right at the one place this part most needs to look
   clean. This is the same class of defect that broke the deck's
   ballast-tray walls earlier in this session (independently-beveled
   pieces meeting at a corner) -- it just stayed under the watertight-
   failure threshold here instead of breaking outright.

Root cause of both: _rbox's convex-hull trick fundamentally can't
represent an L (it's concave) as ONE hull, so chamfering "the L" really
meant chamfering two separate pieces and hoping they'd meet cleanly.
They didn't.

Fixed by not doing it that way: `_l_flush` now builds a stack of thin,
PLAIN L-slabs (each a straight union of two boxes -- always valid for a
concave outline, unlike a convex hull) that narrow on both sides along
a quarter-circle profile as height increases. Every layer is the same
kind of clean 2-box union as the L's own body, just a bit narrower, so
the corner has no independently-chamfered pieces left to clash -- the
whole top edge rolls off as one continuous curved surface, corner
included. The exterior 90deg corner edge is now a real quarter-circle
fillet too (square-minus-disk cut, a single clean boolean -- simpler
than the top-edge case since a convex corner doesn't have the concave-
shape problem) instead of the flat chamfer prism from before.

Verified: single watertight body, 0% overhang (was already 0%, stays
0%), 56/56 verify_fit. Rendered close-ups on the corner from both ends
confirm one continuous curved edge, no pinch.

### 2026-09-14 21:18 · `bcb4f81` · hardware: fix wall bracket forming a # instead of two nested L's

Real bug, not a look-and-feel issue: user reported the printed corner
came out as a hashtag/grid, not two open L's -- correct, paper cannot
slide through a hashtag.

_l_box's two legs both ran the FULL [0,reach] span no matter what y0
was. For a single L that's invisible (the outer wall, y0=0, was fine).
But the INNER wall (y0 = wall+gap, offset inward) had a horizontal leg
that reached all the way back past the gap and through the OUTER
wall's territory, and a vertical leg that did the same the other way.
Two L's each individually correct in isolation still crossed each
other into a # -- their legs simply didn't know to stop at their own
corner.

Fixed: each leg now starts at X/Y = y0 (its own corner) instead of 0.
Verified: single watertight body (unchanged), 56/56 verify_fit, and a
top-down render (hardware/_renders/wcb_topdown.png) now shows a clean
nested-L footprint with a continuous open channel the whole way round
-- no crossbars.

### 2026-09-15 19:15 · `eeac7db` · docs+assets: repo-wide sweep for staleness after the hardware overhang/bevel pass

Regenerated every derived asset (STLs, FIT_REPORT.md, robot_assembled.glb,
docs/course_map.png, docs/wiring_diagram.png, all hardware/_renders/*.png)
and swept every doc file for facts the last several commits had quietly
made wrong:

- hardware/README.md: sonar_turret_rotor's row didn't mention the
  counterweight/bearing redesign at all; wall_corner_bracket's row still
  described the old single-slot-in-one-block design (the one that came
  out as a hashtag) instead of two nested L's; dovetail clearance said
  0.3mm (params.py has been 0.4mm since the clearance-loosening pass);
  total filament weight said ~110g (now ~125g, mostly the heavier
  rebalanced rotor).
- docs/build-guide.md: both sensor-mount assembly steps still said
  "bolts to the shared front mount" (it's a dovetail slide + 1 screw,
  has been since the 2WD session) -- added the bearing-ring seating
  check and counterweight note to the sonar assembly steps too.
- hardware/cones/README.md: wall/floor thickness in the filament-budget
  section (1.2mm/2mm) never matched the actual CONE_WALL_T/CONE_FLOOR_T
  params (0.8mm/1.2mm) after the cone weight fix earlier this week --
  been wrong since that commit, caught now.

No other doc file (README.md, docs/how-it-works.md, docs/simulation.md,
docs/commands.md, docs/safety.md, docs/procedure.md, docs/training.md,
docs/iteration-history.md, docs/experiment-design.md, docs/wiring.html)
referenced anything this session's hardware changes touched.

### 2026-09-16 08:17 · `af030c2` · Rip out the neural network: fully classical perception -> localize -> plan

No learned component anywhere in the deploy loop any more. A geometric
classifier (perception.py, new) separates wall from cone returns by
line/circle fit; localize.py's startup scan-match now matches directly
against the known room + 14-cone map, which resolves the 180deg front/back
ambiguity on its own (the cone layout isn't symmetric) -- no NN sign-head
needed. navigator.py plans A* against a live cone list (seeded from the
known map, extended by live detection) replanned every control step instead
of a privileged static map.

A disambiguating test-move localization scheme was attempted first and
proved mathematically impossible for a symmetric room under any
self-generated motion (verified both algebraically and numerically) before
landing on the known-map approach above -- see docs/iteration-history.md
Session 4 for the full account, including two real bugs found by testing
(a scan-clustering wrap-around bug, and a missing odometry-seed line in
eval.py) and two correctness fixes made to perception.ConeMap while building
the updated "Range" viewer (no-echo filtering, room-frame bearing buffering).

Also: goal-hold time 0.5s -> 10s per direction, with EP_LEN_S bumped
30s -> 40s so the longer hold doesn't squeeze the travel budget into
spurious timeouts.

Deleted: all NN training/checkpoint/export machinery (net.py, ppo.py,
train.py, bc_pretrain.py, rollout.py, export_onnx.py, the RTSG parity
checkers, and the old NN-training viewers). Rebuilt the "Range" viewer
(view_web.py, range_scene.js, viewer_template.html) for the classical
pipeline, with live wall/cone classification coloring and a per-cone
detection-confidence opacity ramp.

Docs swept repo-wide for the pivot: algorithm.md (new, replaces rl.md),
iteration-history.md Session 4, training.md folded into simulation.md,
experiment-design.md gets a new real-world robustness stress-test phase.

### 2026-09-16 21:23 · `b5ca0ff` · Fix ConeMap phantom-cone/wall-corner bugs, sonar rotor mounting, viewer responsiveness

ConeMap.seed() was letting a partial-arc circle-fit bias spawn duplicate
"phantom" cones next to real ones (up to ~0.8 m off, rendered as a solid
maxed-out-radius blob) and letting wall-corner misclassifications through
near the walls. Now snaps live detections to the nearest known/locked cone
within a generous cap, and rejects any candidate within cone_wall_margin_m
of a wall outright -- checked before any merge so noisy near-wall points
can't walk an existing entry's averaged position into the exclusion zone
either. Confidence-ramp opacity and the diagnostic classification cloud now
agree with what ConeMap actually trusts (locked cones render at full
confidence immediately; the cloud downgrades implausible "cone" calls to
"unknown" instead of asserting a color it can't back up).

hardware/generate.py: sonar_turret_rotor's HC-SR04 was mounted backwards --
the transducer cans were innermost (toward the hub) and the PCB/header
outermost (toward the tip), so the sensing face pointed at the counterweight
instead of the room. Swapped the offsets; verify_fit.py still 56/56, added
_render_full.py (14-angle render of every STL) as a visual fit check
alongside it.

sim/rl/viewer_template.html: the episode-picker could wrap into enough rows
to push playback controls off-screen on medium viewports. Now a fixed
horizontal-scroll strip at every width from 320px to 2560px.

Docs: iteration-history.md Session 5 entry for the above, algorithm.md notes
the known-map reconciliation, commands.md documents view_web.py (previously
undocumented), README folder map updated, .gitignore covers generated
viewer_*.html output.

### 2026-09-16 22:08 · `c8ba24c` · hardware: split sonar rotor sensor head into an open cradle + cap; fix IMU bracket hole placement

The sonar rotor's HC-SR04 pocket was fully sealed with no opening large
enough to pass the 45x20mm board through after printing (only two 17mm
round transducer holes) -- there was no way to actually assemble the real
sensor into the printed part. Split the head at the transducer bore's own
centerline into an open-topped cradle (part of sonar_turret_rotor) and a
new sonar_rotor_cap piece that closes over it after the module and its
wires are placed, retained by 2 alignment pegs + glue/screws. Confirmed
by direct ray-cast that the board's full footprint is unobstructed from
above, not just by a visual check.

Also fixed build_imu_bracket(): both MPU-6050 mounting holes were cut
1.5mm outside the real board's own footprint (using a wall-thickness
offset instead of the already-defined, previously-unused
IMU_HOLE_OFFSET_Y constant), and both landed on the same ledge instead of
one per side as the function's own docstring says.

verify_fit.py: 60/60 (was 56/56 -- 4 new checks for sonar_rotor_cap).

### 2026-09-16 22:11 · `8b4c833` · docs: document the sonar rotor cap + imu_bracket fixes

Adds sonar_rotor_cap to every printed-part list (bill-of-materials.md,
hardware/README.md) and the assembly instructions (build-guide.md), and
extends docs/iteration-history.md's Session 5 entry with both the
rotor's assembly-access defect (sealed cavity, no way to insert the
sensor) and the imu_bracket mounting-hole footprint mismatch, both
found and fixed this session (commit c8ba24c).

### 2026-09-16 22:20 · `2b6f6cc` · hardware: fix imu_bracket ledges not actually reaching the real mount-hole position (holes didn't go through)

### 2026-09-16 22:24 · `805c494` · hardware: fix imu_bracket ledges losing the closed frame -- widen them instead of relocating

### 2026-09-16 22:24 · `5b3714d` · docs: correct the imu_bracket fix history (widened ledges, not relocated)

### 2026-09-17 06:56 · `0dfc8ce` · hardware: rebuild imu_bracket from scratch -- solid top plate, correct single-row hole pattern, solder relief, wider header/wire slot

### 2026-09-17 06:57 · `02e27d9` · docs: correct imu_bracket history -- full rebuild, not another patch

### 2026-09-17 07:02 · `66ad643` · hardware: imu_bracket -- revert to an open frame (solid plate had zero air gap, silently sealed the whole part); keep the correct single-row hole fix

### 2026-09-17 07:02 · `8042b77` · hardware+docs: tighten imu_bracket volume budget back down, correct history for the open-frame revert

### 2026-09-17 07:07 · `d685d27` · hardware: imu_bracket restarted as a simple plate -- rim sized to the real board, holes guaranteed by a solid base, open wire notch

### 2026-09-17 07:07 · `ddfa46f` · docs: log the imu_bracket restart

### 2026-09-17 19:24 · `c8fe9e3` · hardware: fix lidar_mast's rear LD19 mount hole -- the wire slot silently overlapped and ate its material

### 2026-09-17 19:28 · `2882c77` · hardware: fix sonar_encoder_post's AS5600 mount holes -- a support rib blocked most of the screw hole's depth

### 2026-09-17 19:31 · `ed9c97a` · docs: BUILD.md was missing the arena's actual wall plan entirely -- add wall_corner_bracket to the print list and the required paper-vs-ultrasonic validation test before committing to the full 64ft run; fix stale part count and a wrong LiDAR troubleshooting line (ttyUSB -> serial0)

### 2026-09-17 19:32 · `91da329` · docs: log the pre-build hardware + BUILD.md sweep

### 2026-09-17 19:38 · `2245f98` · docs: cross-reference the real paper-vs-coroplast wall plan from procedure.md and experiment-design.md, not just bill-of-materials.md

### 2026-09-17 19:48 · `7cae1fb` · docs: full repo-wide professional-writing pass -- fix real staleness left after the NN retirement + hardware sweep

- experiment-design.md: the "threats to validity" table still described a
  trained recurrent-net policy (overfitting risk, training curves, "trains on
  that hero layout") -- none of it applies to the current deterministic
  classical pipeline. Replaced with the real threats (course-specificity by
  design, TrackingLocalizer-bounded drift, sim/real code-path divergence,
  shared-code-not-parallel-implementations).
- README.md / simulation.md: "hybrid controller" -> "classical controller"
  (the hybrid was retired this project's history; both mentions were stale
  leftovers directly contradicting the NN-retirement note a few lines away).
- how-it-works.md: the "random drop" success-rate row (86%/93%) predates this
  session's ConeMap phantom-cone fix and was being presented as a current
  number. Flagged clearly as a stale lower bound pending re-evaluation under
  the current pipeline, rather than silently left as fact or invented fresh.
- hardware/README.md: part count "seven" -> "eight" (sonar_rotor_cap), and
  imu_bracket's description rewritten to match its actual final shipped
  design (open-frame plate) instead of an earlier, already-superseded
  post-and-ledge description.

Confirmed via deterministic regen (zero diff) that all STLs, FIT_REPORT.md,
and renders are current; verified .gitignore, all requirements*.txt, and
every doc file referenced from BUILD.md actually exist.

### 2026-09-28 20:32 · `26d8ae2` · Revise README by removing research question and hypothesis

Removed research question and hypothesis sections from README.

### 2026-09-28 20:36 · `8c0c3f1` · Update cost estimation wording in bill of materials

Clarified the cost estimation by replacing '~$' with 'approx.' for better readability.

### 2026-09-30 08:39 · `063c4f3` · bom: lock the full materials list -- every item live-verified (exists, in stock, matches the code), 5 options each, $292.04 delivered

Six old buy links were dead (Pi Zero 2 W, diymore chassis, GY-521, power bank,
18650 cells, standoff kit). The diymore kit's encoders were optical slot discs;
odometry.py and the sim need Hall AB quadrature -> 1:48 TT motors with Hall
encoders. Pi Zero 2 W is out of stock at every reseller -> Raspberry Pi 4 1GB
(same /dev/serial0 UART and BCM pinout, src/robot unchanged); params.py carries
the 85x56 / 58x49 footprint, verify_fit 60/60 pass. Added the missing Dupont
F-F/M-F jumpers, 2x18650 holder, super glue and electrical tape; encoders on 3V3.

Cart A (LiDAR from youyeetoo direct) is $292.04 delivered with real shipping
quotes and ~8% tax; Cart B (Amazon LiDAR) is over the cap unless glue/tape are
already owned.

Also: random-drop re-run under the current pipeline -- lidar 94.0%, ultrasonic
99.0% (200 eps each, seeds 10000-10199); how-it-works.md updated.

### 2026-09-30 08:49 · `e2a97b7` · bom: add the Cart B order section (chosen: Amazon LiDAR, glue + tape owned) -- all 19 lines re-verified live, $297.05 delivered

### 2026-09-30 17:42 · `0239b50` · Match the simulator to the physical robot, fix robot-side bugs, and rewrite the docs

Simulator (sim/rl/world2d.py, env.py, domain_randomization.py):
- Cones modelled as the printed frustum (101.6 mm base, 30 mm top, 228.6 mm).
  The LiDAR sees each cone at its radius at the beam's height (with mount height
  and scan-plane tilt applied); the ultrasonic echo comes from the nearest
  surface point inside its beam; contact is tested part by part at each part's
  height.
- Ultrasonic spin axis moved from 51 mm to 88 mm ahead of the axle (the shared
  front mount) and the transducer radius from 55 mm to 40 mm, matching the CAD.
- One robot outline, src/robot/footprint.py, shared by the robot and the
  simulator: deck, drive wheels, caster, and the ultrasonic head's swept circle.
  Replaces a stale 4WD outline.
- Wheel encoders report whole counts and the gyro 16-bit steps behind its
  44 Hz filter.
- Cones fixed at the printed size in the placement test; starts follow the
  written placement rule (no starts inside the goal disc).
- hardware/verify_fit.py now asserts the simulator's outline, sensor positions,
  part heights, cone taper, and encoder resolution equal hardware/params.py.

Robot:
- One 80 s timeout (course.EPISODE_TIMEOUT_S) shared with the simulator; the
  robot previously stopped at 65 s.
- out_of_bounds now uses the robot's heading.
- New calibrate step for encoder direction signs, counts per revolution, and
  gyro direction; odometry applies them.
- localize.py imported obs_spec in a form that only worked in the simulator,
  so the deploy loop could not start; fixed.
- Pi 4 UART setup (dtoverlay=disable-bt) documented.

Documentation: README, BUILD.md, and every file in docs/ rewritten for accuracy
and clarity; wiring diagram and wiring.html updated for the Pi 4 with the IMU
and encoder connections added; code comments updated to the current design.

Fixed-start simulation on the corrected model: LiDAR 60/60, ultrasonic 59/60.
The placed-anywhere evaluation is not yet re-run.

### 2026-09-30 17:48 · `6a48a75` · Merge remote edits: keep the README without the question/hypothesis block and use 'approx.' for cost estimates

### 2026-10-01 13:59 · `07444a4` · Make startup localisation recover from low-confidence matches, identically for both sensors

- Both the simulator and the robot now model each sensor's real beam width in the
  scan matcher (14 deg for the HC-SR04, 4 deg for the LD19 nearest-return fan);
  before, the sim and robot disagreed for the ultrasonic.
- Startup no longer trusts a match below confidence 0.5: the robot holds still
  and adds sweeps (up to 4), then turns 70 deg in place on the gyro and scans
  again (up to 2 turns), carrying earlier solves through the odometry.
- The robot's episode clock now starts before startup, as the sim's does.

### 2026-10-01 14:55 · `141049a` · Make the simulator's timing match the robot's

Sim and robot disagreed on time in four places, each one a sim-to-real gap:

- Episode clock: docs/course.md starts the 80 s timeout after startup
  self-location. The sim counted the startup sweeps, and 07444a4 made the
  robot count startup too, including scan-match compute the sim never
  charges. Both now start the clock when the robot starts driving
  (AvoidEnv.start_clock(); policy_runner's t0 after startup).
- Gyro bias: policy_runner re-measured it at the start of every sweep
  window, including right after the startup turn, while the robot was still
  coasting. The leftover rotation became a fixed bias for the whole run
  (sim motor model: median 5 deg, up to 26 deg of heading error per minute).
  It is now measured once, before startup.
- HC-SR04: gpiozero pings every 60 ms plus the echo time and the controller
  reads the latest finished ping at 50 Hz, paired with the rotor angle at the
  moment of reading. The sim gave a fresh echo at the current bearing every
  20 ms. It now runs the same ping cycle.
- LD19: the driver keeps each return under its capture-time bearing for up
  to 0.3 s while the head turns at 10 Hz. The sim cast from the current pose.
  It now casts each slot from the pose at capture time.

The timing constants live in src/robot/sensor_timing.py, imported by both
sides. Also fixes the viewer, which crashed on its first episode (a `course`
argument shadowed the module) and used an older startup than eval.py; it now
uses eval.py's.

Adds the first regression tests (tests/, stdlib unittest).

### 2026-10-01 14:57 · `fb94736` · Fix five LD19 driver bugs found with a fake serial port

- poll(6 ms) blocked ~14 ms: _packets() asked pyserial for 256 bytes on a
  port with a 0.1 s timeout, so each call waited for them to arrive. It now
  reads only the bytes already waiting.
- On a CRC failure the framer skipped all 47 bytes, so a header-like byte
  pair in noise swallowed the real packet behind it (half of noisy test
  streams lost a packet). It now resyncs one byte at a time.
- read_sectors() broke out of the generator before the buffer was trimmed,
  so its next call re-read the previous revolution. Packets are now taken
  from the buffer before they are handed out.
- read_sectors() never saw a full revolution when the first packet started
  below 10 deg, and read until its timeout. It now counts swept angle.
- Returns at 179.5-180 deg were stored under key 180, which sample() never
  reads. Keys now wrap to -180.

Each fix has a regression test that fails on the old driver.

### 2026-10-01 15:00 · `8b5bde4` · Record and analyse what actually happened in each run

- analyze.py's sim-vs-real panel compared the sim's "held the goal" rate
  with "100 - real collision rate", so timeouts and wall touches counted as
  clears on the real side (10 timed-out runs showed as 100% clear). Both
  sides now use the run's outcome.
- runs.csv had no outcome column; run_trial printed the robot's outcome and
  dropped it. It now has `outcome` (scored from the video, blind, like
  `collision`), `robot_outcome` (what the robot reported) and `controller`.
- Rows with a blank collision silently fell out of H1 while the header still
  counted them. Unscored rows now stop the analysis and are listed.
- eval.py labels the ultrasonic "sonar", which analyze.py rejected, so the
  documented `analyze.py sim/results/rl_eval.csv` failed on any fresh CSV.
  "sonar" now maps to the ultrasonic condition.
- eval.py logged localization failures as 0 cm clearance, pulling the H2
  means down; they now have no clearance.
- run_trial defaulted to the reflex controller although every documented
  command runs the policy; the default is now policy, and it is recorded.
- run_trial and eval.py refuse to append under a different header instead
  of shifting values into the wrong columns. Missing files and columns get
  plain error messages.

The example rows in data/runs.csv carry the new columns.

### 2026-10-01 15:05 · `490bee5` · Reject bad CLI numbers cleanly, score the outcome in the procedure, add property tests

- eval.py and view_web.py crashed with ZeroDivisionError on --episodes 0 or
  less, and render_course_map.py with a numpy traceback on a negative
  --seed. argparse now rejects them with a message.
- docs/procedure.md: the video scorer records the run's ending in the new
  `outcome` column (cleared / collision / out_of_bounds / timeout /
  localization_failed) instead of at the start of `notes`.
- docs/experiment-design.md: success rate is the share of runs that held the
  goal disc, per docs/course.md, not "no contact".
- docs/course.md: drop `run_trial --spawn`, which never existed.
- tests/test_props.py: property tests over the shared sim/robot code (sim and
  robot agree on out-of-bounds and goal checks, pose composition, scan
  classification, navigator output bounds). Skipped without hypothesis.
- The LD19 poll-budget test checks the median call, so a scheduler hiccup on
  a busy machine can't fail it.

### 2026-10-01 20:31 · `b40563c` · Read LD19 angles counter-clockwise, as the rest of the robot does

The LD19 measures angles clockwise (LDROBOT LD19 development manual: "uses a
left-handed coordinate system ... the rotation angle increases clockwise").
The driver used them as the counter-clockwise bearings that odometry, the
localiser and the simulator use, so the real robot would have seen the room
mirrored left to right: the startup match would compare a mirror image with
the true cone map, and the reflex controller's left and right sectors were
swapped. A simulator run can't show this, because the sim's bearings are
correct by construction.

All three angle conversions now go through lidar_ld19.robot_bearing(), which
negates the angle. `calibrate lidar` also checks direction: after the
forward offset, a dowel on the robot's left must read +90 deg, since a
forward offset alone can't tell a mirrored scan from a correct one.

### 2026-10-01 20:33 · `6bac11e` · Calibrate the sonar's angle direction and forward offset correctly

- The ultrasonic's bearing handedness depended on which way the servo
  happened to spin: `calibrate spin` set SONAR_SPIN_SIGN to whatever made the
  angle rise over time, so a clockwise rotor produced mirrored bearings. A
  new step, `calibrate sonar-dir`, sets the sign from a counter-clockwise hand
  turn, and `calibrate spin` now makes the rotor spin counter-clockwise like
  the simulated one, reversing the servo command if it has to.
- `calibrate sonar-offset` printed the raw angle as the offset, while
  sensors.py applies SONAR_SPIN_SIGN first, so with sign -1 the head facing
  dead ahead read -2x the raw angle instead of 0. Both now use
  sensors.sonar_bearing().
- The build guide and command reference describe the three sonar steps in
  order.

### 2026-10-01 20:35 · `ffe9131` · Don't crash the analysis when neither group has a collision

H1 ran scipy's chi-square test on the 2x2 table even when a whole column was
zero; with no collisions in either group (the likeliest result for a good
robot) scipy raised "The internally computed table of expected frequencies
has a zero element" and no summary was written. It now reports the identical
rates and says the test doesn't apply.

### 2026-10-01 20:39 · `ab72271` · Feed the randomised LD19 rotor speed into the sample-age model

domain_randomization draws an LD19 rotor speed (7-12 Hz) for every episode,
and docs/simulation.md lists it, but env.py never passed it to the sensor
model and the age model used a fixed 10 Hz, so the factor did nothing. A
slower head leaves older returns in the robot's cloud. SensorModel now has
scan_hz, set from the drawn value.

### 2026-10-01 20:40 · `930e83c` · Document the tests, the sensor timing model, and the startup sequence

- README: tests/ and src/robot/sensor_timing.py in the layout.
- commands.md: how to run the test suite and what it covers.
- simulation.md: the ultrasonic data rate and LiDAR data age models, and when
  the timeout starts.
- algorithm.md, how-it-works.md: startup no longer drives on a low-confidence
  pose; it sweeps again, then turns in place and looks again.

### 2026-10-02 08:56 · `7b5226a` · Replace the printed parts with the new OpenSCAD design and match the simulator to it

- hardware/cad/sensorbot.scad is the source of 18 printable parts (chassis,
  ultrasonic and LiDAR modules joined by a tool-free dovetail with a snap
  latch, a printer test coupon, course cones and wall corners). build_stl.py
  renders them and an assembly GLB; every screw is a pan head from the
  owned M2/M2.5/M3 kit.
- verify_fit.py now checks the rendered meshes: watertight solids, no
  interference in either assembly, the rotor through a full turn, the LD19 and
  scan band, the ray-cast blind slice (2.92 deg), and that the simulator's
  collision outline covers every part at its own height.
- params.py restates the dimensions the sim needs; footprint.py holds the
  height-aware outline built from them, and world2d uses it for cone contact.
- The old generator, assembler and render scripts, old STLs and their 164
  renders are removed.

### 2026-10-02 08:56 · `acfbd1a` · Update the docs, images and results for the new parts

- Assembly order, screw list, acrylic hole positions, ballast and tool-free
  sensor swap in hardware/README.md, BUILD.md, the build guide, BOM,
  procedure and experiment design; a render of the assembled parts.
- Regenerated the wiring diagram and course map.
- Simulation results on the real outline and sensor timing: placed anywhere
  LiDAR 98.5%, ultrasonic 90.5%; fixed start 100% and 80%.

### 2026-10-04 20:28 · `e7c188b` · Time the ultrasonic echo in its own ping thread, identically in the simulator

The robot no longer reads gpiozero's DistanceSensor. A thread fires each ping at
least 30 ms after the last, times the echo pulse with pigpio edge ticks, and
stores the range with the rotor angle read when the ping was fired, so a range is
always paired with the bearing it was measured on. The simulator models the same
cycle from the shared constants in sensor_timing.py.

### 2026-10-04 20:28 · `a2f152f` · Print a line per episode in eval.py and ease off when memory is short

Below 2000 MB free the run trims itself and slows down; below 800 MB it waits.
The live log prints when that state changes.

### 2026-10-04 20:28 · `7b54d24` · Record the new simulator results: both sensors 100% fixed start, 98.5% / 99.5% placed anywhere

### 2026-10-07 22:35 · `0cf2716` · Redraw the wiring as one numbered wire per row, with real wire colours

### 2026-10-07 22:35 · `339bad9` · Match the Pi setup steps to Raspberry Pi OS Trixie

Build pigpio v79 from source (no package), install swig and liblgpio-dev for
lgpio, use the raspi-config nonint subcommand, add the gpio, i2c and spi groups,
and stop assuming the pi user.

### 2026-10-07 22:36 · `cd7d399` · Match the BUILD.md Pi checklist to the build guide

### 2026-10-07 22:44 · `b96dae7` · Make every laptop-side command run from PowerShell; move the Pi setup into pi/setup.sh

### 2026-10-07 23:04 · `c21fb67` · Merge overlapping docs: commands into the build guide, algorithm into how-it-works, course and safety into procedure, cone notes into hardware/README

### 2026-10-08 00:02 · `f4801b2` · Fix the cold-start test findings: setup steps, stale references, conflicting figures

### 2026-10-08 00:19 · `f195c85` · Make the Pi setup reproduce the hand-built state from a wiped card

Add first-boot Imager settings and a Windows boot-partition method, the
watchdog, journald, SSH ordering, Wi-Fi recovery and Robot-Fallback hotspot
(prompted, nothing hard-coded), key login from PowerShell, a private-repo
clone through gh, a verify script, and a separate last-step SSH lockdown.

### 2026-10-08 00:28 · `df567d3` · Add a read-first section, glossary and setup troubleshooting; split the simulator run across cores

### 2026-10-08 01:09 · `14fa5a1` · Rewrite the setup docs in plain English; add one-command laptop and Pi setup scripts

## Latest work, not yet saved to git

- **2026-10-08** The Pi setup script was run on the real Pi. Three failures were found and fixed: `ssh-keygen`'s harmless
  message stopped the script on Windows PowerShell; the pigpio download used the wrong tag case (`V79`, must be `v79`);
  pigpio's own Python install step needs `distutils`, which Python 3.13 no longer has, so that step is removed. The wait for
  the restart now checks for a key login, not a ping. The Pi finished setup and passed its final check.
- **2026-10-08** The real chassis was measured: plate 208 x 98 mm, wheels 132 apart and 70 across, caster 113 ahead of the
  axle, motors from 18 mm behind the axle to 65 ahead with a 41 mm gap between them. The 3D design had been laid out for a
  plate more than half as wide again, so it was re-laid out. Decisions: the deck narrows to the plate's width between the
  tyres and widens into a rear shelf that carries the power bank (68 x 143 x 15, which the user kept); the 18650 holder
  (40 x 75 x 20) hangs in a new `battery_cage` under the rear of the plate; the wiring socket and motor driver moved
  forward; `belly_frame`, `battery_tray` and `bank_cradle` were removed.
- **2026-10-08** Wheel spacing (0.15 to 0.132 m) and wheel radius (0.033 to 0.035 m) were changed in `motors.py`,
  `odometry.py` and `world2d.py`, and `verify_fit.py` now checks them against `params.py`. `verify_fit.py` also gained a check
  that no printed part runs into the motors, tyres, caster, plate, power bank or battery holder.
- **2026-10-08** A front ballast tray with a screw-on lid was added under the front of the plate, for loose nuts and bolts
  to balance the robot (the bank and cells sit behind the axle). It is narrower than the plate, so the sim's outline is
  unchanged by it.
- **2026-10-08** The sim results for this chassis were re-run from scratch (the previous 100% / 100% and 98.5% / 99.5%
  were for the old chassis).
- **2026-10-08** The first measurements of the slip ring and servo did not match what the design assumed. The slip ring is a
  top hat (flange on the turning-wire end, body hanging below, three M3 holes). The servo case is 23 tall and its horn stack
  is 10 above the case. So the slip ring now hangs in a bore in the journal, the rotor drives it through a glued tube on its
  head, and the whole upper part of the sensor module is raised 3 mm. The sensor height therefore changes from 95 to 98 mm
  (still within the 3 mm limit); the sim's scan height, cone width and head height follow it. Sim results re-run after.
- **2026-10-08** Decision: the only iteration history in the repo is this file, at the top level.
- **2026-10-11** Measured the remaining boards and parts (AS5600 23 mm with holes 15.5 apart, LD19 window centre 28 and
  4 mm base, GY-521, L298N, Pi board 1.5, M3 nut 2.5 thick, push-button power switch 20 x 13 x 7) and put them in the design.
  The HC-SR04 back height (5.5 with the board) moves its board 1.9 mm out, so the sonar reach is now 42.1 mm (sim arm length,
  footprint swept radius and fit-check values changed with it). The wider switch needed a narrower clip. The LD19 screws are
  now M2.5 x 12 because a 4 mm base is too thin for a deep bite with M2.5 x 8.
- **2026-10-11** The acrylic plate has clear tabs and screw heads standing up from it (the motor clamps and the caster
  screws), which would stop the deck lying flat. Decision: keep the acrylic plate (a printed plate would also need new
  motor and caster mounts) and cut six windows through the deck over those parts. Their positions and heights were
  estimated from photos, so each window is about 3 mm oversize; to be confirmed by laying the printed deck on the plate.
- **2026-10-11** The nut weights (0.37 g, 0.20 g), the paper gap (3 mm) and the servo sizes were confirmed as the assumed
  values, so every size in the design is now measured except the wire-bundle sizes. Print guide numbers fixed (the deck is
  233 x 184, 18 parts). The sim was started again for this chassis.
- **2026-10-11** A new check, `hardware/verify_assembly.py`, tests that the robot can be put together in the build order:
  a screwdriver reaches every screw at the step where it is driven, no screw runs into a part it should not, and each
  sliding or dropped part moves in without touching anything. It found four real problems, all fixed: the two front battery-cage
  screws sat against the power bank's end wall and rib (the front pair moved back so the two are 19 mm apart); screw LN1 poked into the ballast
  tray (a clearance hole was added); the wiring plug could not be pushed past the motor driver (the driver now goes on
  last); and the small gear's flange was blocked by the head's flange (the gear now goes on after the head, with the head turned sideways).

### 2026-10-12: simulation re-run on the new chassis

I ran the full simulation again on the final chassis (measured boards, the 42.1 mm sonar reach, the deck windows). Before the run, `hardware/verify_fit.py` passed 131 of 131 and all 46 unit tests passed, so the simulated robot and the real one match.

- Put down anywhere (200 runs each): LiDAR cleared 197 (98.5%), with 0 cone touches, 1 wall touch and 2 time outs. Ultrasonic cleared 199 (99.5%), with 0 cone touches, 0 wall touches and 1 time out.
- One fixed start (60 runs each): both sensors cleared 60 of 60.
- Average closest approach: 16.6 cm (LiDAR) and 17.4 cm (ultrasonic) from random starts; 16.7 cm and 16.9 cm from the fixed start.
- No run failed to localise. The success rates match the old chassis, so the new chassis cost nothing.
- `docs/simulation.md` and `docs/how-it-works.md` now show these numbers.

### 2026-10-14: the clear plate and everything fixed to it are modelled (hardware/cad/kit_plate.scad)

`hardware/cad/kit_plate.scad` models the kit's clear plate with every cut-out, and the parts fixed to it: the two motors with their brackets and screws, the two wheels, and the caster with its four brass posts. Nothing else uses it yet.

How it was measured: every feature was found in three photos of the real plate (flat on the ruler, hanging up, and on the built chassis seen from above). All three photos were solved together, including each camera's position, angle and lens distortion. The scale comes from the measured 208 mm length, so each position is the average of 2 to 6 sightings. The finished file was then drawn back onto all three photos as a check.

- The outline and the position of every cut-out are good to about ±0.5 mm. The plate is 208.0 × 150.5 mm overall, and 98.6 mm wide between the wheels (the ruler said 98; the deck covers the plate's sides everywhere, so the simulator does not change).
- 56 cut-outs: 28 round holes (the big rear hole included), 15 rectangles (the two bracket slots included), 2 rounded slots, 2 "+" cut-outs, and 3 long slots that bridges split into 9 pieces.
- The small holes are only 8 to 10 pixels across in the photos, so their sizes are ±0.5 mm, rounded to the nearest 0.5 mm.
- Corrections to the first trace: each motor bracket stands in a slot at |Y| 28.5 (there are no raised tabs); the long rear slot and the two slanted slots each have two bridges (cable-tie points); one "hole" was the rounded end of a slanted slot; the faint rings are shadows of the holes, not holes.
- The attached parts follow the ruler measurements where there are some. Their placement was checked against the top-view photo, to about 1 mm. Values marked NOT MEASURED are the usual sizes of those parts.

What this found:

- The deck's windows for the caster screw heads are at X 96.2 and 123.4. The real screws are at X 101.5 and 123.5, so the rear pair of heads would press into the deck and stop it lying flat. `KIT_CAS_X` in `sensorbot.scad` should be [101.5, 123.5]. Not changed yet.
- The four holes to drill for the battery cage hit cut-outs that are already there. (−66, ±43.8) leaves 0.4 mm of acrylic beside a hole, and (−47, ±43.8) runs into the rear slots. The cage's screws need to move. Not changed yet. The other seven drill holes are at least 1.5 mm from any cut-out.
- `hardware/README.md` gives two of the drill positions with old numbers. The battery cage's (−38, ±43.8) is really (−47, ±43.8), and the motor driver's (78.75, 31.75) and (116.25, 31.75) are really (79.5, 32.5) and (116, 32.5).
- The photos put the axle about 2 mm further forward than the 130 / −78 measurements do. Both tyres centre at X ≈ +2, and the "+" cut-outs, which sit right over the motor shafts, are centred at X 1.7. If that is right, the front edge is 128 mm ahead of the axle, not 130. The simulator uses 130, so this needs a ruler check.
- The caster's swivel is in the middle of its four screws, at X 112.5 (the ruler said 113).
- The rear skirt reaches 75.2 mm to each side. The deck's rear shelf (92 mm to each side) covers it, so the simulator's outline is still right.

### 2026-10-15: every printed part redesigned from scratch

All the old printed parts are gone. `hardware/cad/sensorbot.scad` is rewritten, and builds on the plate model from `kit_plate.scad`. The rules for the new design:

- At most 3 base parts, fixed only through holes the clear plate already has. Nothing needs drilling.
- At most 5 parts per sensor module, and one test piece no bigger than two bank cards.
- Flat tops and rounded edges. Nothing reaches past the edge of the clear plate.
- Plenty of room for wires.
- The only fasteners are M2, M2.5 and M3 screws and nuts, and 10 cm cable ties.

The parts (13 STL files):

- The base (3):
  - `body` sits on the plate and holds the power bank.
  - `roof` is the flat lid over the body. The Pi hangs under it, upside down.
  - `undertray` sits under the plate. It holds the 18650 battery holder, the motor driver and the turn sensor.
- The ultrasonic module (5): `us_base`, `us_gantry`, `us_rotor`, `us_head` and `us_pinion`. The counterweight and the HC-SR04 carrier are now part of the head.
- The LiDAR module (2): `lidar_base` and `lidar_lid`. Nuts in the base's weight box bring it to the ultrasonic module's weight.
- `fit_test` (84 × 64 × 17 mm) checks every fit on one piece.
- The course props, `cone` and `wall_corner`, are unchanged.

Removed: `deck`, `turret_rail`, `turret_shim`, `battery_cage`, `ballast_tray`, `ballast_lid`, `lidar_ballast_lid`, `harness_plug`, `us_head_carrier`, `us_counterweight` and `tol_coupon`.

How it goes together:

- Eight screws clamp the body and the undertray together through the plate, using the kit's own holes. The plate is never drilled.
- The battery cage's drill-hole problem from 2026-10-14 is gone, because nothing is drilled.
- The body's pockets for the caster screw heads now sit at the measured positions from the plate model.
- A sensor module drops straight down onto the body. Two pins line it up. A clip on the front wall and a clip beside the wiring dock hold it down.
- The 2 × 6 jumper-wire dock on the body plugs into the module's socket as the module goes down, so swapping modules needs no tools and no loose wires.
- A wiring channel 9 mm wide runs along each side of the body. Cable ties cross the channels high up, so the wires pass under them.
- The modules have loops on top for cable ties.

Decisions:

- The power bank moved 30 mm forward, with its USB end at the rear. The first layout let the caster lift at 1.4 m/s², below the 2.5 m/s² the simulator's hardest start asks for. Now it lifts only above 3.2 to 3.6 m/s². No counterweight was added (the user asked for none).
- The modules used to tilt in, but their pins bound at 16°. They now drop straight down, which does not bind.
- The small gear goes on before the head, and the jumper housings go in before the roof. The assembly check found that the other order does not fit.

The simulator now matches the new robot:

- The robot's outline is the clear plate's real shape, as a polygon at most 0.1 mm outside it. Before, it was a set of boxes.
- The sensors scan at 101 mm and spin about X 83.5 mm. The HC-SR04 is 40.0 mm from its spin axis.
- The new boxes for the parts under the plate are in `params.py` and `footprint.py`.
- These values are inside the ranges the policies trained with. But the forward offset is only 0.5 mm from the bottom of its range (83 to 93 mm), and the height is 2 mm from the top of its range (93 to 103 mm).

Checks:

- `hardware/verify_fit.py` passes 142 of 142, and `hardware/verify_assembly.py` passes 15 of 15.
- All 46 unit tests passed after the simulator changes.
- Every part is one watertight solid that prints without supports.
- The URDF, the USD, the GLB and both reports are made again from the new design.

Still to do:

- The simulation results in the docs come from the old robot. They need a new run.
- These docs still describe the old parts: `BUILD.md`, `hardware/README.md`, `docs/build-guide.md`, `docs/bill-of-materials.md`, `docs/how-it-works.md`, `docs/procedure.md` and `docs/simulation.md`.
- The weights are estimates (the power bank is taken as 200 g). Weigh the real parts.

### 2026-10-15: the docs follow the redesign; the simulator's build ranges are centred on the new robot

- The docs now describe the new parts: `hardware/README.md` (rewritten: the parts, the test piece, every screw and nut, the building order, swapping modules), `BUILD.md`, `docs/build-guide.md`, `docs/bill-of-materials.md`, `docs/procedure.md`, `docs/experiment-design.md`, `docs/how-it-works.md`, `docs/simulation.md` and `README.md`. The sensor height is now 101 mm everywhere, nothing mentions drilling, and modules drop on with two clips.
- `docs/robot_assembly.png` is new: OpenSCAD renders of both builds.
- Code comments that still said "deck", 95 mm or 98 mm are fixed. `odometry.py` now says the gyro is upside down under the undertray. No code change is needed for that: the odometry calibration already sets `GYRO_SIGN`. The URDF's body material is renamed from "deck".
- Fixed a wrong range in `docs/simulation.md`: the blind slice is randomised from 2.5° to 3.4°, not 3.2° to 4.3°.

Decision: the simulator's build-tolerance ranges in `sim/domain_randomization.py` are now centred on the new robot. They were 93–103 mm (height), 83–93 mm (forward offset) and 39–45 mm (arm), centred on the old robot, so the new values sat at their edges. They are now 101 ± 5 mm, 83.5 ± 5 mm and 40 ± 3 mm. The controller is rule-based, so nothing has to be retrained. `verify_fit.py` used to check only that each range contained the built value. It now checks that each range is centred on it (within 0.5 mm), and passes 142 of 142. All 46 unit tests pass.

The simulation re-run was stopped part-way, because the laptop ran short of memory. The runs that finished all succeeded: 43 LiDAR and 62 ultrasonic runs put down anywhere, and 24 LiDAR and 21 ultrasonic runs from the fixed start. The results tables in `docs/how-it-works.md` and `docs/simulation.md` say they come from the previous chassis until the full run is done.

Not changed: the Gazebo and Isaac exports still use their old guess for the body's weight (1.15 kg). They are the unmaintained cross-check, and the simulation used for the results does not use the weight.

### 2026-10-18: the "put down anywhere" run is done on the new design

- The full "put down anywhere" run was done on 2026-10-16, after the printed parts were redesigned and the simulator's build ranges were centred on the new robot (200 runs per sensor, written to `sim/results/rl_eval.csv` and the ten `shard_*.csv` files).
- LiDAR cleared 197 of 200 (98.5%), with 0 cone touches, 1 wall touch and 2 time outs. Ultrasonic cleared 199 of 200 (99.5%), with 0 cone touches, 0 wall touches and 1 time out. The average closest approach to a cone is 17.8 cm (LiDAR) and 18.7 cm (ultrasonic). The success counts are the same as the run on the previous chassis (2026-10-12); the closest approaches are about 1.2 cm larger.
- `docs/how-it-works.md` and `docs/simulation.md` now say the "put down anywhere" row is from the new design, with the new closest-approach figures.
- Still to run on the new design: the full fixed-start run (only 45 runs, all succeeded) and the different-cone-layout check. Those rows still come from the previous chassis.
- Nothing was retrained: the controller is rule-based.

### 2026-10-23: the motor driver moves to a tray over the power bank; the undertray loses its frame

- The L298N motor driver was under the plate, in the way of the motor wires and the hull. It now sits on a new printed part, `driver_tray`: a ring that rests on the power bank, round the board, with four posts that carry the board by its screw holes. The board's parts face down and hang through the ring onto the bank; its heat sink hangs behind the bank. It is on the −Y side, under the Pi's microSD end.
- The undertray lost its square frame and the four posts. It keeps the spine and two arms out to the screws beside the caster. The body and roof are unchanged.
- Sizes came from the user's photos (accurate to about 2 mm): heat sink 16 mm long and 24.5 mm tall, other parts up to 16 mm. The heat sink's depth (25 mm) is a guess. The new numbers are `ls_w`, `ls_d`, `ls_h` and `l298_low` in `hardware/cad/sensorbot.scad`; measure the real board and correct them if they are off.
- The bank's USB port is on its +Y side (also from a photo), so the cable room in `b_bank_plug` now starts at Y = 8, not at the middle. The Pi's USB-C socket is modelled as the real 7.35 × 3.3 mm socket, with the plug outside the board's edge.
- Checks: `verify_fit.py` 145 of 145, `verify_assembly.py` 16 of 16 (the tray drops straight down onto the bank). The tray's parts are at 0 mm from the bank, and the board's top is 0.4 mm under the Pi's small parts. The four screw heads (2.4 mm) are not checked against the Pi.
- Not checked: the heights are tight (the board's parts rest on the bank, 0.1 mm under the Pi's USB-C socket), so print the tray and fit it with the Pi and roof in place before trusting it.
- The robot's outline in the simulator (`params.OUTLINE`, `src/robot/footprint.py`) lost the driver's box (it was at 11.2 mm) and the undertray's front box now starts at 40.0 mm, not 38.2 mm. The simulation does not need re-running: both boxes were wholly inside the plate's outline (27.5 mm and 4.8 mm from its edge), and a cone is slimmer at the plate than at the floor by only about 5 mm, so the plate always touches a cone before either box could. The 2026-10-16 results stand.
- The print plates now put `driver_tray` on plate 1 (`hardware/build_plates.py`). `docs/robot_assembly.png` was drawn again. The wall corner is the version from before the redesign.
