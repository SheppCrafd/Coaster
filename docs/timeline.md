# Timeline — 6 weeks

Assumes ~6 weeks from start to board due. If you have closer to 4, compress
Weeks 2–3 and drop the extended lighting factor.

## Week 1 — design locked, everything ordered
- [ ] Read `experiment-design.md`; write the final question + hypotheses into `LOG.md`
- [ ] **Order the LiDAR** (longest shipping)
- [ ] Order Raspberry Pi + microSD
- [ ] Order chassis kit, L298N, HC-SR04 3-pack, SG90, power bank, 18650 + charger, wiring kit, standoffs
- [ ] Start the spend log in `bill-of-materials.md`
- [ ] Flash Raspberry Pi OS Lite; SSH in; install packages (`build-guide.md` §1)
- [ ] Collect the 5 obstacles; buy painter's tape; pick a phone light-meter app

## Week 2 — mechanical build
- [ ] Assemble chassis, mount motors and wheels
- [ ] Wire L298N ↔ Pi ↔ 18650 pack; **common ground**; add kill switch
- [ ] Motor drive test; straight-line trim; speed calibration to ~0.25 m/s
- [ ] Build the arena (tape 2×2 m, start jig, reference ruler)
- [ ] Set up the overhead camera position; mark tripod feet

## Week 3 — sensors integrated
- [ ] LiDAR: get a live `scan()` in Python; apply the forward-angle offset; ASCII-radar selftest
- [ ] HC-SR04 + servo: divider wired; sweep + `scan()` selftest
- [ ] Write `avoidance.py` against the shared `scan()` interface
- [ ] First end-to-end drive with each sensor; tune `STOP_CM`, PWM, `PIVOT_MS`
- [ ] Measure and record scan latency for both sensors

## Week 4 — pilot + freeze
- [ ] 5 pilot runs per sensor on obstacle #1 and #3
- [ ] Fix bugs; re-verify speed and mass parity
- [ ] Two people score 3 pilot videos; check clearance agreement
- [ ] Pass the **pilot gate** checklist in `procedure.md`
- [ ] `git commit` + `git tag pilot-frozen`; do not touch `avoidance.py` again
- [ ] Finalize `procedure.md`; print the run-log sheet / block schedule

## Week 5 — data collection
- [ ] Sessions 1–5 (obstacles 1–5), 20 runs each = **100 runs**, all filmed
- [ ] Battery voltage logged every run; recharge/rotate packs
- [ ] Copy `runs.csv` + videos off the Pi after every session (back up twice)
- [ ] (If time) extended lighting factor → +100 runs

## Week 6 — analysis + board
- [ ] Score every video (blind); build the sensor↔run-ID key last
- [ ] Join labels; run `analysis/analyze.py`; check the figures
- [ ] Write results + discussion; state limitations honestly
- [ ] Build the tri-fold from `poster/board-outline.md`
- [ ] Dry-run the 2-minute explanation; prep answers to "why not just use a camera?"
- [ ] Buffer: re-run any session with a discovered protocol slip

## If you fall behind — cut in this order
1. Extended lighting factor (Week 5 add-on)
2. Obstacle #2 (bottle) and #5 (dowel) — keep 1 (flat), 3 (soft), 4 (angled): the
   hypothesis-critical three. 10×2×3 = 60 runs.
3. Drop to 7 runs per cell (note the reduced power in the write-up).

Do **not** cut: the pilot gate, blind scoring, battery-voltage control, or code
freeze. Those are what make it "legit."
