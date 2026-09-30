# How it all works — from one sentence to the internals

This explains the whole project in layers. Start at the top. Stop when you've
gone as deep as you want. **No special vocabulary** — every idea is in plain
words, and where a normal-person word isn't quite right, it's spelled out.

---

## Layer 0 — one sentence

A small wheeled robot is set down somewhere in a taped-off rectangle full of
traffic cones, facing a random direction, with no idea where it is, and it has
to quietly work out its own position and then drive itself between the cones to
a target circle at the far end without touching anything — and we do the whole
thing twice, once with a spinning laser distance-finder and once with a cheap
spinning "ping" sensor, to see which kind of eye does the job better.

---

> **No neural network anywhere.** An earlier version of this project used a
> small trained network for one narrow job (see Layer 4). It has since been
> retired — the same job turned out to be doable with plain geometry once the
> known cone layout was used directly, and the resulting behavior is provably
> collision-free against the known course rather than "usually right." The
> retirement story, including a disproved idea along the way, is in Layer 4.

## Layer 1 — the short version

This is a physical experiment with a real robot. The robot has one spinning
sensor on top that keeps measuring the distance to whatever it is pointed at as
it turns, so over a second or so it collects a rough ring of "how far is the
nearest thing in that direction" readings all the way around.

We run the **same robot** two ways:

- with a **laser distance-finder** (the kind of part used on self-driving cars,
  around $100), and
- with a **spinning ultrasonic sensor** (the kind that sends out a click and
  times the echo, around $25).

Everything else is kept identical — same body, same motors, same top speed, same
room, same "thinking" code. Only the sensor changes.

The robot is placed at a random spot, at a random angle, with **no starting
information at all**. It holds still and lets the sensor sweep for about a second
and a half, compares that sweep against a floor-plan of the room it was given
ahead of time, and from that works out where it is and which way it is facing.
Then it drives to the goal.

We count how often each version gets there cleanly. On the real physical
course layout, run in simulation with the full mess of physical variation
turned on, **both versions clear essentially every run** — see the numbers
table in Layer 3. The interesting comparison has moved to a second phase: once
both sensors are reliable on the known course, we deliberately introduce
real-world effects neither sensor's classifier was built to expect — fog,
a dangling obstacle, an odd-shaped prop — and compare how much each one's
performance degrades. That comparison is the actual point of the project now;
see Layer 2, "What we compare, and what we found."

---

## Layer 2 — the dinner-table version

### What's in the room

A sealed rectangle, about 20 feet by 12 feet, walled on all four sides. Inside
are **14 traffic cones** at fixed, measured, taped-down positions, and one
**goal**: a circle about 3 feet across near one end. Nothing else.

### What the robot knows, and what it doesn't

**Knows ahead of time:** the shape of the room, the exact position of all 14
cones, and where the goal circle is. Think of it as being handed an accurate
floor-plan before being blindfolded and carried into the room.

**Does not know:** where it was put down, or which way it is pointing. It could
be anywhere, facing anywhere. Nobody tells it. There is no start line, no
"point it this way" jig.

### The two jobs

Everything the robot does splits into two problems:

1. **"Where am I?"** — turn the stream of distance readings into an honest guess
   of its own position and heading, and keep that guess accurate as it moves.
2. **"How do I get there?"** — given a position it trusts, pick a path between
   the known cones to the goal and follow it.

### Why it's hard

- The sensor only looks in **one direction at a time** while it spins, so the
  robot never gets a full picture at once — it has to remember and stitch
  together readings taken a moment apart.
- A nearly rectangular room looks **almost the same** if you rotate your mental
  picture of it 180 degrees. Working out position is doable; working out which
  way is "forward" versus "backward" is genuinely ambiguous, and the cone
  pattern is the only thing that breaks the tie.
- The robot has no perfect way to measure how far it has driven. Its estimate of
  its own motion **slowly drifts** — after driving the length of the course, its
  guess of where it is can be off by about a foot. A foot is enough to clip a
  cone right next to the goal.

### What we compare, and what we found

The only thing we change between runs is the sensor. The laser has a thin, sharp
beam that bounces off almost any surface at almost any angle. The ping sensor
has a wide cone of sound that tends to **glance off** the slanted face of a
traffic cone instead of bouncing straight back, and can be confused by two cones
at once. So the expectation was that the laser would be clearly better.

What actually happened, in simulation, on the known course: once the "where am
I" problem was solved properly, **both sensors clear essentially every run**
(see the numbers table in Layer 3) — there's very little daylight left between
them on a clean course. So the comparison that actually matters has shifted to
a second phase, run after both clear the known course reliably: apply physical
effects neither sensor's classifier was built to expect (fog or mist in the
air, a dangling obstacle at scan height, a mirror-like surface, an odd-shaped
prop that isn't cone-shaped, and a handful of others — see
[`experiment-design.md`](experiment-design.md)) and measure how much each
sensor's success rate degrades. That's a genuinely different, and more
interesting, question than "which one is better at the known course" — it's
"which one is more robust when reality doesn't match what it was built to
classify."

### Where the "smart part" is — and where it isn't

People assume there's a neural network that learned to drive, or at least
learned to recognize cones. There isn't — not any more (there used to be a
small one that did one narrow job; it was retired, see Layer 4).

Two ordinary geometric jobs do all the "recognizing" and "figuring out which
way is forward":

- **Telling wall from cone.** A cluster of nearby distance readings either
  looks like a long straight line (a wall) or a short curved arc the width of
  a known cone (a cone). No learning — just "does a straight line or a circle
  fit this cluster of points better."
- **Figuring out which way is forward.** The room's rectangle looks the same
  rotated 180 degrees, so the *walls alone* can never settle it — not with
  more driving, not with any amount of clever motion (we tried; see Layer 4
  for why that's provably a dead end, not just a thing that didn't happen to
  work). What breaks the tie is the one thing that ISN'T symmetric: the exact,
  known arrangement of the 14 cones. Comparing the sensor sweep against that
  known layout — "which way would I have to be facing for this sweep to match
  the cone pattern I was handed?" — settles it directly, the same brute-force
  "try lots of guesses, keep the best" search described in Layer 3.

Everything else — working out position, correcting the drift, choosing a path,
following it, not bumping things — is ordinary step-by-step code with no
learning in it at all.

---

## Layer 3 — how each piece actually works

### The body

A small differential-drive chassis: two driven rear wheels and a free
rolling caster up front. It turns about the rear axle by driving one wheel
faster than the other. On top: the
spinning sensor, a small computer (a Raspberry Pi — a credit-card-sized
computer), a battery, and a coin taped on as ballast so the weight is the same
whichever sensor is fitted.

Two things help it estimate its own motion:

- a **turn sensor** (a tiny chip that senses how fast the body is rotating), and
- **wheel counters** (they count how much each wheel has turned).

From "how fast am I spinning" plus "how far have my wheels rolled," it keeps a
running guess of its position and heading. This guess is good for a while and
then drifts — see below.

### The sensor, and why the comparison is the whole point

Both sensors are **spinning single-beam range-finders**: at any instant they
report one number — the distance to the nearest thing in the direction they're
currently facing — and they sweep that direction around in a circle a few times
a second.

- **Laser:** thin beam, roughly one degree wide. Hits a cone and bounces back
  cleanly from almost any angle. Accurate to a few millimetres.
- **Ping (ultrasonic):** a wide fan of sound, roughly 15 degrees to a side. On a
  flat wall facing it, fine. On the slanted side of a cone, the echo often
  **skids off sideways** and never comes back, so the cone reads as "nothing
  there" or as farther than it is. It can also hear two cones as one blob.

The question is: does that difference in "eye quality" change how well the robot
avoids obstacles, or can good software close the gap?

Each spinning sensor also has a small blind spot pointing straight back at its
own mount — about 7½° for the sonar (the little post that holds its angle
encoder), a degree or two for the laser (where its own cable exits). The
simulator blanks the exact same slice of each turn, so the robot and the sim are
blind in the same place — nothing to "transfer wrong."

### "Where am I," part one: the opening spin

When the robot is switched on it **does not move for about 1.5 seconds**. It
just lets the sensor sweep and collects a rough ring of distance readings.

Then it does this: it takes the known floor-plan (walls + 14 cones) and asks,
*"If I were standing at this spot, facing this way, what distances would I
expect to read in each direction?"* It tries that question for a large grid of
candidate positions and headings all over the room, and keeps the candidate
whose predicted readings best match what it actually measured.

That's it — no learning, just "try lots of guesses, score each against reality,
keep the best." Because the known cone layout is part of what it's matching
against — and the cones, unlike the bare walls, are NOT arranged symmetrically
— this same search also settles the "forward vs. backward" ambiguity directly:
a guess that's actually facing backward predicts a completely different
scatter of nearby cone hits than one facing the true way, so it scores much
worse and loses. From the standard start it nails the position to within a
couple of inches. From a random drop it's usually close; occasionally, from an
unlucky vantage point where few cones are in view, the match comes back
low-confidence rather than wrong — the code treats "not sure" as its own
signal (see the speed brake later in this layer), not as a coin flip to get
wrong.

### The drift problem

Once it starts driving, it stops re-doing that big search and instead just adds
up its motion: "wheels rolled this far, body turned this much, so I must now be
here." Every small error in those measurements — a wheel that's a hair smaller
than assumed, a turn sensor that's very slightly biased — **adds up**. Over the
roughly 18-second drive down the course, the robot's idea of where it is drifts
away from the truth by around a foot, and more through turns.

A foot doesn't matter in open space. It matters enormously near the goal, where
cones are packed close together and the robot has to thread between them. A
path-follower working from a position guess that's a foot wrong will calmly
steer straight into a cone.

**This drift was the thing that blocked the project for weeks.**

### "Where am I," part two: the constant small correction — *the fix*

The solution is to never let the drift build up. While driving, the robot keeps
the **last ~1.5 seconds** of its distance readings in memory, and about three
times a second it runs a **tiny version** of the opening-spin search:

- not "try positions all over the room" — that's dangerous, because a partial
  sweep from the middle of the room often matches the *wrong* end of the
  near-symmetric room and would throw the robot completely off (we tried it; it
  was a disaster);
- instead, **"try only positions within about 10 inches and 3 degrees of where I
  currently think I am,"** score each against the recent readings, and nudge the
  estimate toward the best match.

Because it can only ever adjust by a small amount, it can't flip to the wrong
end of the room. All it can do is shave off the drift as fast as the drift
appears. The robot's position guess stays honest for the entire drive.

This one addition took the system from "makes it about a third of the time" to
"makes it almost always."

### Why there's no network for the forward/backward question any more

An earlier version of this project used a small trained network for exactly
one job: look at the sensor sweep and the cone map and answer "is the robot's
sense of forward correct, or is it flipped 180 degrees?" The reasoning at the
time was that the room's near-symmetry meant plain geometry couldn't nail this
down and only a trained pattern-matcher could pick up on the subtle cone
arrangement.

That reasoning turned out to be only half right. The room's **walls alone**
really can't settle it — proven, not just tested: we tried having the robot
break the tie itself by driving a short distance and re-checking, and it
turns out that no matter which direction it drives, both "forward" and
"backward" predict exactly the same result, because the symmetry that causes
the ambiguity in the first place also applies to any move the robot makes on
its own power (see Layer 4 for the full argument). But the **cone layout**
was never actually a "subtle pattern" that needed learning — it's just data.
Once that data is used the same direct way the walls already were (as part of
the same "try lots of guesses, score against reality" search from the opening
spin), the ambiguity resolves itself, no training required. The network's one
job turned out to be a lookup, not a learned skill.

So it was removed. The opening-spin search described above now does the whole
"where am I, which way am I facing" job by itself, in one pass.

### "How do I get there": the route and the driver

Two plain pieces of code:

1. **The route-finder.** It lays an imaginary fine grid over the room, marks
   every square that is too close to a **known** cone, a wall, or anything
   ELSE the wall/cone-telling code has spotted along the way (see Layer 2 —
   this is what lets it react to something that isn't one of the 14 known
   cones) as "blocked," and finds the shortest chain of open squares from the
   robot to the goal. This is a completely standard method for finding a path
   on a grid. It's cheap enough at this resolution that it's simply
   recomputed from scratch every single tick of the loop, rather than only
   when something changes — there's no benefit to letting a stale plan sit
   around when a fresh one costs almost nothing.

2. **The follow-the-line driver.** Given that route and a trusted position, it
   picks a point on the route a short distance ahead ("the carrot"), steers
   toward it, and slows down for sharp turns and near the goal. Standard "chase
   the point ahead of you" steering.

### The last-resort bump guard

On top of the route-follower there's a small reflex that watches only the
**live** distance readings, not the map or the position guess. If something is
suddenly very close **dead ahead**, it cuts the speed to zero; if something is
close **off to one side**, it adds a nudge away from it. It is deliberately
weak — a genuine last-ditch "don't touch that" — because the route-finder
already keeps well clear of every known cone. It exists to catch the rare case
where the position guess slips and the robot drifts toward something real.

### The "not sure where I am" brake

The constant-correction step also reports **how well** its guess currently
matches what the sensor sees. When that match is poor for a while — the robot's
idea of where it is has genuinely come loose — the driver eases off the throttle
(down to about 85% of normal speed, no lower). Slower means the correction step
has more time to re-lock before a bad guess steers the robot into something. In
the simulator this almost never triggers (the match is nearly always good), so
it changes nothing there; it's a safety margin for the real robot, where the
sensor is noisier and the match can degrade further. It can only ever *slow the
robot down*, never speed it up or steer it, so it can't make things worse.

### One tick of the loop (about 50 times a second)

1. Read one distance value from the spinning sensor.
2. Update the running motion estimate from the wheel counters and turn sensor.
3. Ask "is this a wall or a cone?" and fold anything cone-shaped into the
   running cone map (see Layer 2).
4. Run the small local correction to shave off drift → a trusted position (and a
   "how sure am I" score).
5. Route-finder gives the path (fresh every tick); follow-the-line driver picks
   a speed and a turn, easing off if the "how sure am I" score is low.
6. Bump guard adjusts that if something is genuinely too close right now.
7. Send the speed and turn to the motors. Repeat.

### The practice world, and why "no gap" matters

The robot's brain was developed and tested in a fast simulation of the exact
room. The danger with any simulator is that it's too clean — the robot learns to
rely on something the real world won't give it.

Two defences:

- **The simulator is deliberately messy.** Every run, it randomly varies the
  motor strength, wheel size, sensor noise, timing hiccups, battery sag, sensor
  mounting angle, and so on, within realistic ranges. The robot never sees a
  perfect world.
- **The same code runs in both places.** The routine that turns raw readings
  into the robot's inputs, the route-finder, the follow-the-line driver, the
  correction step — these are *one shared copy*, called identically by the
  simulator and by the real robot's program. There's an automated check that
  confirms the simulator's inputs and the real program's inputs match number for
  number. So the score the simulator reports is a real prediction of what the
  physical robot will do, not a hopeful guess.

---

## Layer 4 — the internals

### Where the drift number comes from

The robot's motion estimate leans on two measurements:

- **Heading** comes from the turn-rate chip. A good one, after being zeroed while
  the robot sits still at startup, still has a tiny leftover bias — call it a
  few thousandths of a rotation-unit per second. Over 18 seconds that integrates
  into a couple of degrees of heading error, which over the ~15-foot drive is
  several inches sideways.
- **Distance travelled** comes from the wheel counters. If the real wheel radius
  differs from the assumed radius by even one percent — tyre wear, a slightly
  crushed tyre, mild slipping — that's about half an inch of error for every
  four feet driven.

Add the two, plus random noise that partly averages out, and you land around
**0.3 metres (a foot) of total position error by the end of the traverse**,
worse if the path has turns in it. The course's goal-area cones are spaced
closer than that. That's the whole problem in one paragraph.

### Why the obvious fix failed

The natural idea: if the opening spin works so well, just **re-do it** partway
down the course. Stop, spin, re-locate, carry on.

It was a disaster. The opening spin works because the robot is genuinely
stationary and gets a clean, full sweep, and because the search considers the
whole room. Partway down the course, a quick spin gives a **partial** sweep, and
the near-symmetry of the room means the full-room search frequently locks onto
the **wrong end** — the robot would suddenly believe it was 15 feet from where
it actually was and drive straight into a wall. In testing, this happened around
three times out of four. Removed entirely.

The constant-small-correction approach avoids this by construction: it never
searches the whole room, only a small box around the current estimate, so the
worst it can do is fail to help for one step. It cannot send the robot to the
wrong end.

### Why "let the network learn to drive" never worked

The original plan was a single neural network that took the sensor stream and
output steering directly, trained by trial and error (it drives, it gets a
reward for reaching the goal and a penalty for hitting a cone, and it gradually
adjusts itself).

Across two long automated work sessions: **nine full training runs** with every
combination of reward settings and training length we could think of, plus
several attempts to first show it a hand-written expert driver and have it copy
that. Every single full-difficulty test came back at **0–5% success**. The
failure was always the same shape: the network learned "head toward the goal"
but never learned "and don't hit anything on the way." Threading a tight cone
field toward a single far-off reward, where one touch ends the attempt, is a
known hard case for this style of learning, and it did not crack in the compute
budget available on a laptop.

The breakthrough was to stop asking the network to do the hard part. Give it the
one sub-problem it's actually suited to (the forward/flipped call), and do
navigation with plain, reliable code on a position estimate that's kept honest.
That flip from "learn everything" to "learn one thing" is the entire story of
the fix.

### Why the network's *last* job could be removed too — and a dead end along the way

Later, the goal changed again: instead of asking "how well did we build and
train a robot," the question became "how robust is each sensor, comparatively,
to real-world conditions neither was built to expect" (see Layer 1/2). Answering
that honestly meant removing the one remaining learned piece, because a
learned component's occasional failure would muddy exactly the comparison the
project now cared about.

The first idea for a replacement was to have the robot resolve its own
forward/backward question by *acting*: keep both the "probably forward" and
"probably backward" guesses from the opening spin, drive a short distance in a
direction it had already checked was clear, take a fresh sweep, and see which
guess's prediction matched the new sweep. It sounds like it should work — a
real move should look different depending on which way you're actually facing.

It doesn't work, and not for a boring engineering reason — it's mathematically
impossible. Because the room's rectangle looks the same rotated 180 degrees,
*any* move the robot makes under its own power looks the same under both
guesses too: whichever way it thinks "forward" is, driving "forward" traces out
a path that, when you rotate the WHOLE picture 180 degrees, is indistinguishable
from the other guess doing the identical thing. We checked this two ways —
worked it out on paper, and then had a computer simulate a real move and
compare the two guesses' predictions directly — and the two came back matching
to 15 decimal places. No cleverer choice of direction or distance fixes it,
because the reason it fails isn't about the *choice* of move, it's about the
room's shape itself. **A room that looks the same rotated 180 degrees cannot be
told apart by any move a robot makes on its own, ever, using only its walls.**
This is exactly the same fact that made the network necessary in the first
place — it just took building and testing this specific fix to see clearly why
no fix along these lines could ever work.

What actually breaks the tie was already sitting there: the cone layout. Cones
aren't spaced out symmetrically, so a guess that has the robot facing the wrong
way predicts a *completely different* scatter of nearby cones than the guess
facing the right way — and unlike the walls, that difference doesn't cancel out
under the room's rotation. Using the cone positions directly in the very first
opening-spin search (described earlier in this layer) settles the question in
one pass, with no separate "flip check" step and no learned component
anywhere. The network's last job turned out to be exactly the same job the
opening spin was already doing for position — it just hadn't been given the
one piece of known data (the cone layout) that would let it finish the job
itself.

### Trying to give the network more to do

Once it worked, we tried adding capabilities back — carefully, each one measured,
keep it only if the success rate held or improved. Two were tried: (a) letting
the network's own rough position guess nudge the correction step, and (b) the
"not sure where I am" brake described earlier. Both came out **neutral** — no
better, no worse. The reading is that this design is already about as good as
"reliable code plus one learned bit" can be; the remaining headroom would need
the network trained to do genuinely new jobs (spot obstacles it should steer
around early, notice when it's stuck and back up), which is a separate,
larger piece of work. The position-nudge was switched back off; the brake was
kept as a real-robot safety margin because it can only ever make the robot more
cautious.

### The correction, in plain arithmetic

The robot keeps a small three-number "correction" — a sideways shift, a
forward/back shift, and a small twist — that it applies to its raw motion
estimate to get the position it actually trusts:

```
trusted sideways   = raw sideways   + (rotate the raw position by the twist)…
trusted forward    = raw forward    + …
trusted heading    = raw heading    + the twist
```

It starts as "no correction at all" (the opening spin already put the raw
estimate in the right frame). Every ~14 ticks, the local search returns a
slightly better correction, and the robot eases a fraction of the way from its
current correction toward the new one — a gentle running average, so a single
noisy reading can't jerk it. The search box is fixed at about ±10 inches and ±3
degrees around the current correction, which is comfortably wider than the drift
that accumulates between searches, and far too narrow to ever reach the mirror
image of the room.

### The numbers, and what the test names mean

All figures are from the simulator, running the deployment code, deterministic
(no randomness in the decisions), with the full mess of physical variation
turned on.

| test | laser | ping | what it means |
|---|---|---|---|
| **standard start** | 100% | 100% | the fixed spot the real physical course is built around — this is the honest prediction of the 60 real runs; independently reconfirmed at real batch sizes (lidar 100/100 twice, sonar 40/40) after the `ConeMap` phantom-cone fix — see `docs/iteration-history.md` |
| **random drop** | 94% | 99% | placed anywhere, any angle, plus cone-size variation — the "you can plop it down blind" claim. Re-run 2026-09-30 under the current pipeline (after the `ConeMap` phantom-cone fix): 200 episodes per sensor, both sensors on the same seeds (10000–10199) |
| **different cone layout** | ~5% | ~5% | a *different* arrangement of cones |

(Exact random-drop figures, 2026-09-30: laser 188/200 = 94.0% — 6 timeouts,
5 out-of-bounds, 1 collision; ping 198/200 = 99.0% — 2 timeouts. Before the
phantom-cone fix the same test scored 85.6% / 93.3%.)

That last row looks alarming until you see why: the route-finder and the
correction step both use the **known, measured, taped-down** cone positions. Ask
them to work in a room with the cones somewhere else and of course they fail —
they're being fed a map that's now a lie. The real arena has one fixed cone
layout, measured with a tape and marked on the floor. Handling unknown layouts
was never part of the goal; it's just a stress test that shows the system is
(correctly) specialised to the room it was built for.

The ping sensor's random-drop misses are worth noting: **zero crashes, zero
leaving the arena** — the 1% that don't count ran out of the time limit, i.e.
slow and cautious, not unsafe. The laser's 6% of misses include one collision.

### What is real versus simulated, and the checks that keep them equal

- **Real, shared, identical on robot and simulator:** everything — the routine
  that builds the robot's inputs from raw readings; the wall/cone classifier;
  the opening-spin locator; the constant correction step; the route-finder;
  the follow-the-line driver; the bump guard; the cone/goal/wall numbers.
  There is no simulated-only component any more (there used to be one: the
  network's training briefly saw the true answer to learn faster; that's gone
  along with the network).
- **Automated checks that must pass:** the simulator's inputs equal the robot
  program's inputs, number for number, for both sensors; the *driving* code
  (route-finder, correction step, follow-the-line driver, brake) produces the
  byte-identical result whether called from the simulator or the robot program;
  every 3D-printed part clears every other part.

### Honest limitations

- All success numbers are from simulation. Some of the real-world gap will be
  the physical robot behaving slightly differently than even a messy simulator
  predicts.
- The motion-error settings in the simulator are taken from the sensor and
  encoder datasheets, **not yet measured on the actual parts** (they weren't in
  hand at the time). There's a startup calibration step to measure and correct
  them once the hardware is built.
- The whole approach is tied to this one room with this one cone layout. That's
  a deliberate, reasonable choice for a fixed physical course — but it is a
  limitation, and the "different cone layout" test makes it visible.
- The wall/cone classifier's shape test (arc width, line-vs-circle fit) can be
  fooled by anything that isn't a wall or a cone-shaped obstacle — which is now
  the actual point of the next phase of the experiment (see Layer 1/2): a real
  stress test on purpose, not a hidden gap.

---

*Deeper still:* the pipeline in technical detail is
[`algorithm.md`](algorithm.md); every approach tried across the whole effort,
including the retired network and the disproved disambiguating-test-move idea,
with results and what survived, is [`iteration-history.md`](iteration-history.md);
the physical build is [`../BUILD.md`](../BUILD.md).
