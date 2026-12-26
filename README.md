# armlab

<p align="center">
  <img src="docs/hero.svg" alt="armlab: a six-axis arm with a spherical wrist, solved in closed form and checked against forward kinematics" width="100%">
  <img alt="code licence" src="https://img.shields.io/badge/code%20licence-MIT-1f6f43?style=flat-square">
  <img alt="ci" src="https://github.com/youssef-volt/armlab/actions/workflows/ci.yml/badge.svg">
</p>

<p align="center">
  <a href="demo/index.html"><b>Interactive demo</b></a> &nbsp;·&nbsp;
  <a href="results/bench.md"><b>Full benchmark</b></a> &nbsp;·&nbsp;
  <a href="#method"><b>Method</b></a> &nbsp;·&nbsp;
  <a href="#limits"><b>Limits</b></a> &nbsp;·&nbsp;
  <a href="#reproduce-it"><b>Reproduce it</b></a>
</p>

<p align="center">
  <img alt="python" src="https://img.shields.io/badge/python-3.10%2B-0d1117?style=flat-square&logo=python&logoColor=63e6be">
  <img alt="deps" src="https://img.shields.io/badge/deps-numpy%20only-0d1117?style=flat-square">
  <img alt="tests" src="https://img.shields.io/badge/tests-207%20passing-0d1117?style=flat-square&logoColor=63e6be">
  <img alt="demo" src="https://img.shields.io/badge/demo-no%20host%2C%20open%20the%20file-0d1117?style=flat-square">
  <img alt="licence" src="https://img.shields.io/badge/code%20licence-not%20chosen-0d1117?style=flat-square">
</p>

A six-axis arm with a spherical wrist, its forward and inverse kinematics, and a benchmark that
says how wrong the answer is instead of how good the method is. The closed form is checked against
the arm itself: joints inside the limits, forward kinematics to a pose, solver asked to get back,
and the pose it returns compared with the pose it was given.

Two things it does not do. It does not simulate dynamics, and it is not a model of a specific
commercial arm. It is the standard 6R geometry with link lengths in the range of a small industrial
machine.

## Run it

```bash
pip install numpy matplotlib
python3 -m armlab timing 0 0.3 -0.4 0 0.5 0   1.2 -0.5 0.9 0.6 -0.3 1.1      # closed-form inverse kinematics against the forward kinematics it came from
python3 tests/test_armlab.py
```

## What is worth reading, and where

This file is long because each claim is checked rather than asserted. Four results carry most of it,
in the order they build on each other:

- **[Where it cannot go](#where-it-cannot-go)** - a 1.5 m by 1.35 m vertical slice of the workspace,
  coloured by whether a target is clear of the world and holdable at 2 kg, clear but too heavy, or
  blocked by the floor or the arm itself.
- **[How long a move takes](#how-long-a-move-takes)** - a rest-to-rest move as a trapezoidal profile
  with a speed and an acceleration limit on every joint. A joint vector that satisfies the position
  limits is a pose, not a move.
- **[Can it hit itself](#can-it-hit-itself)** - every link as a capsule, swept over poses, and the
  poses a reach check alone would have passed.
- **[What it can hold](#what-it-can-hold)** - the gravity torque on each joint against its limit,
  which is what turns "reachable" into "reachable and holdable". At the all-joints-zero pose, joint 2
  carries 38% of its limit.

The [demo](demo/index.html) runs in the browser from the repo, the [method](#method) section says how
the closed form is checked against the arm itself, and the [Limits](#limits) say what this model does
not do.

## What it measures

| measure | value |
| --- | --- |
| poses solved inside the joint limits | **2,000 of 2,000** |
| closed-form solutions per pose | 8.0 |
| position error, median | **1.1e-16 m** |
| position error, worst | 5.5e-16 m |
| orientation error, worst | 3.0e-11 deg |
| joint vector recovered exactly (to 1e-6 rad) | 2,000 of 2,000 |
| numeric IK success from a zero seed | 56.2% |
| Levenberg-Marquardt success from a zero seed | 58.2% |
| numeric IK success with 4 restarts | 76.7% |
| numeric per solve, against the closed form | over 10x |
| reachable share of a 1.5 x 1.35 m vertical slice | 37.0% |
| of that, blocked by the floor or by the arm itself | 9.3% |

The per-solve times used to be in that table in milliseconds, and they are not any more: a wall-clock
measurement is the one number here a re-run cannot reproduce, so committing it made `results/bench.json`
differ from a fresh clone's on the third digit every time. What the timing section argues from is the
ratio, which is stable to a few percent and is what the row above keeps; the milliseconds are printed
by `armlab bench` and deliberately not committed.

The closed form lands on the joints that made the pose, so the error is machine precision and the
number is boring on purpose: it is the control that says the geometry, the branch selection and the
limit handling are right. The interesting numbers are the two next to it. A from-scratch numeric
solver, seeded at zero, fails nearly half the time on the same poses, and four restarts only get it
to 76.7%. That is what the closed form buys, measured rather than asserted.

The obvious next question was whether a better numeric solver would close that gap, so the benchmark
now runs Levenberg-Marquardt beside the fixed-damping solver. It does not close it: 58.2% against
56.2% on the same 1,000 poses, for 17.6 ms a solve against 6.3. Adaptive damping is not the limiting
factor here, and the reason is in the failure reasons rather than in the tuning: 417 of the 418
failures end at a joint limit, where the step is fine and the *path* is wrong. That is a seeding
problem, which is what the restart number is about, and no amount of damping fixes it. On smaller
samples the two solvers swap places within a few poses, so the two-point difference is itself close
to noise, and the honest summary is that LM buys nothing here for triple the time.

## The demo

`demo/index.html` is one self-contained page with no build step and no network calls. Drag the
target, or tick the sweep box and watch the arm follow the solver around the base. Every joint
vector on the page is an exact solution for the target, and the error printed under the arm is the
forward-kinematics check of that solution, computed in the browser.

The picture below is a capture of that page, and `tools/make_screenshot.py` is what takes it: run it
after any change to the page, or the README shows a page that no longer exists. A test holds every
image here to a command in the reproduce block, so a figure with nothing behind it fails.

One card on that page is not a property of the arm: the per-solve time is wall-clock from
whichever machine ran the benchmark. Re-running `bench` and then rebuilding the page therefore
changes that number and nothing else, which is exactly the kind of change a reader should not have
to investigate, so the card says so and a test keeps the label there.

<p align="center">
  <a href="demo/index.html"><img src="results/demo_screenshot.png" alt="armlab demo page: target sliders, the arm drawn in axonometric view, joint angles and the measured error" width="760"></a>
</p>

<p align="center">
  <img src="results/arm_anim.gif" alt="the arm driven by the closed-form solver through a ring of eight targets, tool error printed per frame" width="420">
  <br>
  <sub>Eight targets, solved in sequence, the arm interpolating between the chosen branches. The error
  printed each frame is the forward-kinematics check, and it stays at machine precision.</sub>
</p>

## What the arm looks like

<p align="center">
  <img src="results/arm_poses.png" alt="the arm in three configurations: reaching forward and down, elbow folded with the wrist rolled, reaching up and back" width="100%">
</p>

<p align="center">
  <img src="docs/pipeline.svg" alt="pipeline: tool pose, closed-form solver, joint limits, nearest branch, forward-kinematics check; the numeric solver runs the same poses for comparison" width="100%">
</p>

## Where it cannot go

<p align="center">
  <img src="results/reachability.png" alt="reachable targets in a vertical slice with the tool pointing straight down: teal where the arm is clear of the world and can hold the pose at 2 kg, amber where it is clear but cannot hold it, grey where the pose is reachable but the arm hits the floor or itself" width="620">
</p>

The slice is 1.5 m wide and 1.35 m tall at y = 0, with the tool pointing straight down, and it now
runs below the pedestal plane so the floor is in the picture rather than in a caveat under it. 37.0%
of it can be reached: the dashed circle is the geometric outer reach, and everything between it and
the reachable band is lost to the joint limits, mostly the elbow. A planner that treats "inside the
circle" as "reachable" will spend a lot of time failing.

Of the cells the kinematics can reach, 9.3% have no branch that clears the world: the arm folds into
itself just below the base, and below the floor line at -0.35 m the tool has nowhere to be. That is
the collision answer from `armlab collide` applied to the whole map instead of to random poses, and
it is the reason the two sections share one figure now.

The amber fringe is the third question. Of the cells that are both reachable and clear, 91% can also
be *held* at 2 kg of payload, and the 9% that cannot sit at the outer edge, where the arm is stretched out and the
shoulder is carrying the most. Reach and torque fail in the same direction, but not at the same
distance, and the figure is drawn from the same code that answers `armlab torque`.

<p align="center">
  <img src="results/roundtrip.png" alt="left: position error histogram at machine precision; right: numeric IK success against the quality of the starting guess" width="100%">
</p>

<p align="center">
  <img src="results/singularity.png" alt="manipulability along a path with the numeric iteration count on a second axis" width="720">
</p>

The numeric solver's failures are not random: they cluster where the arm loses authority. Along a
path that passes through a stretched configuration the manipulability dips and the iteration count
climbs at the same step. The start-guess panel is the same story from the other side: give it a seed
within 0.1 rad of the answer and it converges 96.5% of the time, give it zeros and it manages 56.2%.

The closed form has the same singularity from the other side, and until now it was handled only well
enough not to divide by zero. At a wrist pitch of zero the two rolls become one rotation: only
`q4 + q6` is fixed, and any split between them describes the same pose. The decomposition used to
answer `q4 = 0` always, so solving for a pose the arm was already holding could hand back a joint
vector that is exact and still not the configuration the arm is in.

| how the pose was solved | joint vector returned | position error | distance from the held joint |
| --- | --- | --- | --- |
| held, and given as the preferred branch | `0.4, 0.6, -0.9, 0.7, 0.0, 0.5` | 8e-17 m | 0.00 rad |
| from zeros | `0.4, 0.6, -0.9, 0.0, 0.0, 1.2` | 8e-17 m | 0.70 rad |

Both rows solve the same pose to machine precision, which is what makes the first the right answer
for a controller and the second a surprise. The decomposition now takes the preferred joint
vector and splits the free rotation to match it, so the arm keeps the joint it was using; with no
preferred branch the old `q4 = 0` answer is still what comes out, and every other number in this file
is unchanged.



## Method

**Forward kinematics, twice.** `robot.forward` multiplies the frame chain: base rotation, 120 mm
lift, shoulder, 300 mm upper arm, elbow, 260 mm forearm, then a three-roll wrist and 80 mm to the
flange. `robot.screw_forward` computes the same pose as a product of exponentials about the joint
axes read off the home configuration. They are written from different formulas, and they agree to
3.3e-16 across 200 random joint vectors. That agreement is what lets the rest of the numbers be
trusted: a sign error in the chain would break it.

**Inverse kinematics, closed form.** The wrist axes meet at a point, so the wrist centre
`p_w = p - L6 * R z` fixes the first three joints with plane geometry:

```
r  = ±hypot(p_wx, p_wy)                 two base branches
v  = L1 - p_wz
c3 = (r² + v² - L2² - L3²) / (2 L2 L3)  two elbow branches, or none when |c3| > 1
q2 = atan2(v, r) - atan2(L3 sin q3, L2 + L3 cos q3)
```

The wrist is then a ZYZ decomposition of `R03ᵀ R`, which gives two more branches, so at most eight
exact solutions per pose. `ik.analytic` returns all of them, `ik.solve` drops the ones outside the
joint limits and picks the one nearest a seed. When nothing survives the limits it says so and hands
over to the numeric solver.

**Inverse kinematics, numeric.** Damped least squares on the geometric Jacobian with a backtracking
line search and joint-limit clipping. It exists to be compared against, not to be the answer.

**Parity.** The demo's JavaScript is a port of the same algebra, and `tools/parity_check.py` runs it
under node on 41 poses and compares the whole solution set with Python's: worst joint difference
7.5e-13 rad, worst position error 3.2e-16 m, and the same refusals. Without that check the page would
be a drawing of a robot.

## How long a move takes

A joint vector that satisfies the position limits is a pose, not a move. `armlab/timing.py` turns a
rest-to-rest joint move into a trapezoidal profile on the path parameter, with a speed and an
acceleration limit on every joint:

```bash
python3 -m armlab timing 0 0.3 -0.4 0 0.5 0   1.2 -0.5 0.9 0.6 -0.3 1.1
```

```
move        +0.000  +0.300  -0.400  +0.000  +0.500  +0.000 -> +1.200  -0.500  +0.900  +0.600  -0.300  +1.100
duration    0.767 s
set by      joint 1, the tightest of the six

joint   peak speed   limit   headroom
  1        2.000    2.000       0.0%
  2        1.333    2.000      33.3%
  3        2.167    2.500      13.3%
  4        1.000    3.000      66.7%
  5        1.333    3.000      55.6%
  6        1.833    3.000      38.9%
```

<p align="center">
  <img src="results/time_scaling.png" alt="left: the trapezoidal path parameter and its derivative; right: the six joint speeds against their limits" width="760">
</p>

Because the path is a straight line in joint space, each joint's speed is its travel times the path
speed, so the tightest joint sets the pace for all six: here the base joint uses its whole 2 rad/s
while the wrist has a third of its limit left. That is a property of the straight-line path, not of
the arm. A move too short to reach the limit is triangular and reports the lower peak speed rather
than pretending it hit the limit. `tests/test_armlab.py` checks the duration against the closed-form
trapezoid and that no sampled joint speed exceeds its limit.

### The time is only the kinematic half

That 0.767 s is a statement about speeds, not about motors. Ask the same move what torque it needs
and with a payload on the tool the answer can rule the timing out entirely:

```bash
python3 -m armlab timing 0 0.3 -0.4 0 0.5 0   1.2 -0.5 0.9 0.6 -0.3 1.1 --torque --payload 1.2
```

```
torque      at this pace the move needs 107% of joint 2's limit.
            it fits at 1.50 times the time: 1.148 s, with joint 2 at its limit.
```

Slowing a move by a factor k divides every joint speed by k and every acceleration by k squared, so
the inertial and velocity terms fall as one over k squared while the gravity term does not fall at
all. The time scale that fits is therefore not a ratio of torques, and `time_scale_for_torque` finds
it by bisection: it re-times the move at each trial and recomputes the inverse dynamics. The same
move, at the same pace, against payload:

| payload | torque at 0.767 s | what it takes |
| --- | --- | --- |
| none | 42% of joint 2 | fits as timed |
| 1.0 kg | 96% of joint 2 | fits as timed |
| 1.1 kg | 102% of joint 2 | 1.08x the time, 0.82 s |
| 1.2 kg | 107% of joint 2 | 1.50x the time, 1.15 s |
| 1.3 kg | 112% of joint 2 | 3.84x the time, 2.95 s |
| 1.4 kg | 118% of joint 2 | does not fit at any speed |

The table is checked against `results/torque_scale.json` by the test suite, cell by cell, so a
hand-edited number fails rather than ageing quietly; `python3 tools/torque_scale.py` rebuilds it.

The last row is the interesting one. Past about 1.35 kg the move does not fit at twelve times the
time either, because the torque that fails is no longer inertial: at the worst pose along the path
the arm needs 12.5 N m just to hold 1.4 kg up against a 12 N m joint limit. No amount of slowing
down fixes a pose the arm cannot hold, and the tool says so rather than returning a very slow move.
Between 1.1 and 1.3 kg the time scale grows far faster than the torque ratio, which is the same cliff
seen from the other side: as the payload approaches the static limit, the margin left for
acceleration goes to zero.

## Can it hit itself

Reach and torque both ignore the third constraint a cell has: the arm is a physical object, and some
of the poses it can reach are poses where it would hit its own wrist or the table. Every link is a
capsule here, a line segment with a radius, so the check is the distance between two segments minus
their two radii, plus a floor test on the lowest point of each capsule. Links that share a joint are
skipped, because they touch at that joint by construction.

```bash
python3 -m armlab collide --sweep --poses 2000
python3 -m armlab collide --sweep --poses 800 --table-half 0.45 --table-top -0.05   # with a table
```

```
| what | value |
| --- | --- |
| poses checked | 2000 |
| collision free | 1483 (74.2%) |
| margin required | 50 mm |
| tightest pose | -192.0 mm on link4-floor |
```

A quarter of the poses inside the joint limits are not usable as they stand, and the breakdown says
where they go: 200 poses put the tool through the table, 168 put the forearm through it, and 149 hit
the arm itself (92 of them the wrist back into the upper arm). The margin matters as much as the
geometry. Halving the assumed capsule radii takes the collision-free share from 74.2% to 81.4%, so
the radii are the weakest number here, exactly as the assumed thermal path is in a motor model.

The pose that fails worst is worth a look on its own: the tool reaches 192 mm below the plane the
arm is bolted to. With `--q` the command prints the full clearance table for one pose instead:

```bash
python3 -m armlab collide --q 0 0 0 0 0 0
```

```
| pair | clearance (mm) |
| --- | --- |
| link2-link4 | +185.0 |
| link1-link3 | +210.0 |
| link2-floor | +425.0 |
| link3-floor | +435.0 |
| link4-floor | +440.0 |
| link1-link4 | +475.0 |
```

The arm is taken to sit on a 350 mm pedestal, so the floor test is against a plane 350 mm below the
base. That assumption is what makes the floor numbers mean anything: this arm can swing well below
its own base plane, so a table flush with the base would collide with most of the workspace.

### A path is only checked where it was sampled

Every clearance number above is measured at points, and a collision can sit between two of them.
`path --refine` closes that: it splits any interval that is longer than the clearance at its own ends,
because in that distance the arm can travel far enough to close the gap, and repeats until every
interval left is shorter than its own clearance. The result says how many samples it added and how
many intervals are still longer than the minimum step, so the residual risk is a number rather than an
assumption.

```bash
python3 -m armlab path --line -0.22 0.02 0.05 0.22 0.02 0.05 --points 5 --down --margin 0.01 --refine
```

Five samples across the base report a tightest clearance of 14.6 mm and call the path clear against a
10 mm margin. Refined, the same path takes 40 samples and reports 13.1 mm: still clear, but 10%
optimistic before. On a path that does cross something the difference is bigger - the line behind the
base has three of its five samples inside the margin, and the refined path finds 151 of 163 - so the
coarse answer does not just blur the number, it understates how much of the move is in the bad region.

The cost is nothing where the path is clear: the pick-and-place line above keeps its 11 samples,
because every interval there is already shorter than the clearance at its ends.

### And then the table it is bolted to

The floor test above is a single plane, which is generous: an arm is mounted on something, and that
something is a slab the links sweep through on the way to a low pose. `--table-half` and
`--table-top` put that slab in the world as an axis-aligned box centred on the base axis, and the
clearance is the distance from each capsule to the box, sampled along the capsule axis.

```bash
python3 -m armlab collide --sweep --poses 800 --table-half 0.45 --table-top -0.05
```

```
| what | value |
| --- | --- |
| poses checked | 800 |
| collision free | 385 (48.1%) |
| margin required | 50 mm |
| tightest pose | -190.0 mm on link4-floor |
```

The same 800 random poses, with and without a table:

| table half extent | top surface | collision free |
| --- | --- | --- |
| none | - | 75.5% |
| 0.30 m | -0.10 m | 52.9% |
| 0.45 m | -0.05 m | 48.1% |
| 0.60 m | 0.00 m | 45.4% |

A table the arm can actually be bolted to removes between a quarter and a third of the poses the
floor-only model calls clear, and the wider the slab the more it removes. That is the size of the
assumption the single floor plane was making: the numbers above it are not wrong, they are answers
about an arm in an empty room.

Two bounds to keep with it. The clearance to the box is sampled along each capsule rather than solved
in closed form, so it can only look larger than it is - the same direction of error as the path
sampling. And a table is not a fixture: no cable, no vise, no work piece, and the table itself has no
thickness below its top surface, so the model cannot catch a link passing underneath the edge.

### The limits are six boxes, and the arm cannot use all of them

`--sweep` counts poses, which answers how much of the box survives. It does not say where. The joint
limits are six independent boxes, and a joint whose range is fine on its own can be unusable because
of where the other five are: the shoulder and the elbow fold the arm into its own base and into the
floor. `collide --box-usage` walks each joint's own range with the other five held at a pose the arm
can be in, and counts the share of that walk that is collision free:

```bash
python3 -m armlab collide --box-usage --poses 200
```

```
| joint | range | usable | usable range |
| --- | --- | --- | --- |
| 1, base | 6.28 rad | 100% | 6.28 rad |
| 2, shoulder | 4.80 rad | 79% | 3.79 rad |
| 3, elbow | 5.20 rad | 82% | 4.26 rad |
| 4, wrist roll | 6.28 rad | 98% | 6.13 rad |
| 5, wrist pitch | 4.00 rad | 96% | 3.84 rad |
| 6, wrist roll 2 | 6.28 rad | 100% | 6.28 rad |

200 poses, each joint walked in 21 steps with the other five held at a pose the arm can be
in (273 draws to find those). The joints are not equally usable: 1 (base) keeps 100% of its
range and 2 (shoulder) keeps 79%, so a limit written as six independent boxes overstates the
space the arm can actually be commanded into. Half of the box's 64 corners are clear at a 50
mm margin (32 of them), and the base and the two wrist rolls only rotate the arm, so those
64 corners are really eight distinct ones.
```

The two joints that rotate the arm about its own axis keep all of their range, because turning the
whole arm never closes a gap; the shoulder keeps 79% and the elbow 82%, and the fifth of each that
goes is the part that puts the forearm through the pedestal or the wrist into the upper arm. So a
control layer that trusts the box will command poses the arm cannot be in, and the failure is not
uniform: it is concentrated in the two joints that decide where the arm is in space.

### The same table under a path

The sweep above is poses. `armlab path` asks the other question - follow this curve and tell me the
tightest clearance along the way - and until now it only knew about the floor, so a path could be
reported clear of the world while dragging the forearm through the bench. `--table-half` and
`--table-top` now go through the path check as well, so both checks are about the same cell.

```bash
python3 -m armlab path --line 0.15 0 0.20 0.35 0 0.20 --points 41 --down --margin 0.02 \
        --table-half 0.45 --table-top -0.02
```

```
Line: 41 points, 0.200 m, feed 0.10 m/s, 2.00 s, tool orientation down

| what | value |
| --- | --- |
| max path error | 1.67e-16 m |
| unreachable points | 0 |
| largest joint step | 0.026 rad |
| branch stayed put | yes |
| joint speeds inside limits | yes |
| worst joint | 3 at 18% of its limit |
| table in the world | half extent 0.45 m, top at -0.02 m |
| tightest clearance | -5 mm (table at point 28) |
| clear of the world | no, 35 of 41 points inside the 20 mm margin |

Closed-form IK at every point, each solved on the branch nearest the previous one. No dynamics: the speed column is the feed rate divided into joint motion, not a torque.
```

Without the table the same line is clean: 41 points, no unreachable point, the branch holds, and the
tightest clearance is 32 mm on link2-link4 with the world reported clear. On a bench whose top is
20 mm below the base plane it is inside the table at 35 of its 41 points, tightest -5 mm at point 28.
The tool is 200 mm above that surface the whole way; the forearm is not, and no floor test can see it.

The same two bounds apply as in the pose sweep, and they point the same way: the box clearance is
sampled along each capsule, so -5 mm is the optimistic end of what the forearm is doing. The
reach-and-stroke sweep (`armlab sweep`) still runs against the floor alone.

## What it can hold

Kinematics says where the arm can be. It does not say the motors can hold it there. With a mass on
every link, the gravity torque on each joint is the sum of `J_i^T (0, 0, -m_i g)` over the links
distal to it, and comparing that with a torque limit per joint turns "reachable" into "reachable and
holdable":

```bash
python3 -m armlab torque 0 0 0 0 0 0
```

```
| joint | gravity torque (N*m) | limit (N*m) | usage |
| --- | --- | --- | --- |
| 1 | +0.00 | 12.00 | 0% |
| 2 | +4.51 | 12.00 | 38% |
| 3 | +1.28 | 6.00 | 21% |
| 4 | +0.00 | 1.20 | 0% |
| 5 | +0.00 | 1.20 | 0% |
| 6 | +0.00 | 1.20 | 0% |

Holds: yes. Worst joint 2 at 38% of its limit.
```

Stretched out flat, the shoulder carries 4.51 N*m and the elbow 1.28 N*m, and both match the hand
calculation in the tests: each distal mass at its own distance, summed. The base joint turns about
the vertical and gravity never loads it, and at that pose the tool hangs along the wrist pitch axis,
so it does not load that either.

The interesting question is not one pose but the whole reachable set, and it has an answer:

```bash
python3 -m armlab torque --payload-sweep
```

```
| tool payload | poses the joints can hold | worst joint usage |
| --- | --- | --- |
| 0.0 kg | 100.0% of 800 | 37% |
| 0.5 kg | 100.0% of 800 | 60% |
| 1.0 kg | 100.0% of 800 | 84% |
| 2.0 kg | 42.2% of 800 | 137% |
| 3.0 kg | 9.8% of 800 | 203% |
| 5.0 kg | 1.1% of 800 | 333% |
```

For this arm statics is not the binding constraint until the payload gets heavy: with nothing on the
tool, every pose the kinematics allow is also a pose the joints can hold, using at most 37% of the
shoulder. Somewhere between 1 and 2 kg the shoulder runs out and the holdable set collapses to 42%,
then to 10%. That is the useful shape of the answer: the reach map above is the real limit for a
light tool, and the torque limits take over for a heavy one.

Masses, centres of mass and torque limits are **assumed** for an arm this size, not measured, and
this table is statics: no inertia and no velocity term. The section below adds those, so the same
question can be asked about a moving arm.

### What the encoders cost

Every number above assumes the joints land exactly where they are told. They do not: an encoder
reports a whole number of counts per revolution, so the joint the controller holds is the one it
asked for rounded to the nearest count, and the tool pays for that through the Jacobian. `armlab
encoder` measures it over 200 random in-limit configurations:

```bash
python3 -m armlab encoder
```
```
| encoder counts per rev | joint step | median | p90 | worst |
| --- | --- | --- | --- | --- |
| 1024 | 0.352 deg | 0.891 mm | 1.670 mm | 2.341 mm |
| 4096 | 0.088 deg | 0.218 mm | 0.412 mm | 0.684 mm |
| 16384 | 0.022 deg | 0.052 mm | 0.105 mm | 0.182 mm |
```

The error follows the joint step, so four times the counts is four times less error: 0.89 mm median
at 1024 counts per revolution, 0.22 at 4096 and 0.05 at 16384. The spread matters as much as the
median. At 4096 counts the worst configuration is 0.68 mm, three times its median, because an
extended arm multiplies the same angle error into a longer distance.

Two practical readings. A 150 mm stroke checked to a millimetre is inside the resolution of a 1024
count encoder, so the path numbers in this README are about geometry and not about how closely a real
arm would follow them. And a millimetre tolerance is a claim about the encoders unless it is several
times 0.2 mm.

### The same encoder on a path

The table above rounds a joint vector at a random pose. A path asks the same question at every
waypoint: the solver puts the tool exactly on the curve, and then the encoder moves each joint by up
to half a count. Follow the circle from "Following a path" and round every waypoint:

```bash
python3 -m armlab encoder --path
```
```
| encoder counts per rev | joint step | median | p90 | worst |
| --- | --- | --- | --- | --- |
| 1024 | 0.352 deg | 0.828 mm | 1.343 mm | 1.905 mm |
| 4096 | 0.088 deg | 0.233 mm | 0.373 mm | 0.482 mm |
| 16384 | 0.022 deg | 0.056 mm | 0.099 mm | 0.119 mm |
```

The numbers land where the pose table said they would: 0.23 mm median at 4096 counts, 0.48 mm worst,
against a path the solver otherwise follows to 1e-16 m. So the path figures in this README are a
claim about geometry, and a real arm with a 4096 count encoder would follow the same curve about a
quarter of a millimetre wide.

### The other half: a zero offset does not average out

Rounding varies with the commanded joint angle; repeating exactly the same angle need not change
it. A wrong joint zero is a fixed angular offset across all poses. Repeating a pose cannot remove it.

```bash
python3 -m armlab offsets
```
```
| joint zero offset | median | p90 | worst |
| --- | --- | --- | --- |
| 0.05 deg | 0.620 mm | 0.829 mm | 1.075 mm |
| 0.10 deg | 1.240 mm | 1.659 mm | 2.150 mm |
| 0.20 deg | 2.482 mm | 3.320 mm | 4.299 mm |
```

Put the two tables side by side and the priority is obvious. A 4096 count encoder costs 0.22 mm of
median rounding error at the tool; a 0.1 degree offset on every joint gives 1.24 mm median error,
about six times as much. If a millimetre matters, calibrating the joint zeros is worth more
than the next size of encoder.

The first sweep applies the same magnitude to all six joints with fixed random signs. It is one
combination, not a worst-case bound; errors from different joints can reinforce or cancel.

To isolate a joint, use the same poses and measure both the tool origin and its orientation:

```bash
python3 -m armlab offsets --joint 1 --deg 0.1
python3 -m armlab offsets --joint 6 --deg 0.1
```

| joint at 0.10 deg offset | median position | worst position | median rotation | worst rotation |
| --- | --- | --- | --- | --- |
| 1 | 0.445 mm | 1.040 mm | 0.100 deg | 0.100 deg |
| 6 | 0.000 mm | 0.000 mm | 0.100 deg | 0.100 deg |

Joint 6 rotates about the tool-origin axis in this model. A position-only check would miss its zero
error. For an off-axis tool tip the same error can move the tip too.

### What a calibration buys back

A zero offset is only visible through what the tool does, and one pose gives three numbers for six
unknowns. Measure the tool at a few known configurations, solve the linearised relation
`dp = J(q) doff` for the offsets, and apply the correction:

```bash
python3 -m armlab calibrate --deg 0.1
```
```
| zero offset | poses | median before | median after | worst after | rotation after |
| --- | --- | --- | --- | --- | --- |
| 0.10 deg | 3 | 1.240 mm | 0.002 mm | 0.004 mm | 0.100 deg |
| 0.10 deg | 6 | 1.240 mm | 0.001 mm | 0.003 mm | 0.100 deg |
| 0.10 deg | 12 | 1.240 mm | 0.000 mm | 0.001 mm | 0.100 deg |
| 0.10 deg | 24 | 1.240 mm | 0.001 mm | 0.001 mm | 0.100 deg |
```

Three poses are enough to take 1.24 mm of tool error to 2 um on this arm, which is the point: a zero
offset is cheap to remove once something measures the tool, and expensive to leave in. The rotation
column is the part a position-only calibration cannot fix. It stays at exactly the offset, because
the wrist-roll zero turns the tool about its own axis and never moves the origin - the same blind
spot the per-joint table above shows from the other side. A real calibration measures a 6-D pose, not
a point.

### What measuring the orientation buys

A point is not what a tracker hands back. `calibrate --pose` fits the same measured configurations
twice, once through the tool origin and once through the origin and the tool orientation, so the
difference is the price of throwing half of each measurement away.

```bash
python3 -m armlab calibrate --deg 0.1 --poses 3 6 12 --pose
```

```
The same measured poses fitted twice on 200 random in-limit configurations: once with the
tool origin only, once with the origin and the tool orientation.

What the tool does after the correction, over the test poses:

| offset | poses | position after | rotation after, point | rotation after, pose |
| --- | --- | --- | --- | --- |
| 0.10 deg | 3 | 0.002 mm | 0.0999 deg | 0.0004 deg |
| 0.10 deg | 6 | 0.001 mm | 0.1000 deg | 0.0003 deg |
| 0.10 deg | 12 | 0.000 mm | 0.1000 deg | 0.0001 deg |

And what the fit itself got wrong, against the offset that was actually applied:

| offset | poses | worst offset left, point | worst offset left, pose |
| --- | --- | --- | --- |
| 0.10 deg | 3 | 0.1000 deg | 0.0004 deg |
| 0.10 deg | 6 | 0.1000 deg | 0.0002 deg |
| 0.10 deg | 12 | 0.1000 deg | 0.0001 deg |

The position column barely moves - it is already at a micron from three points - and the
rotation column collapses: the wrist-roll zero is invisible to a point and obvious to a
pose. The second table says the same thing from the other side, as the fit's own error
against the offset that was actually applied: a position-only calibration leaves a tenth of
a degree of offset in the model however many points it is given, and three 6-D poses leave
four thousandths of one.
```

The position column barely moves - a micron from three points either way - and the rotation column
collapses from a tenth of a degree to four thousandths of one. The second table is the same statement
as the fit's own error: a position-only calibration leaves the wrist-roll offset in the model however
many points it is given, because those points do not contain it. Three 6-D poses do, and the offset
comes back to 0.0004 deg. That is the whole argument for measuring a pose rather than a point, and it
costs nothing on the position side: the orientation rows are extra equations, not a trade.

The weighting is a choice: rotation enters the fit multiplied by 0.25 m so that a radian and a metre
are comparable in one least-squares problem. The weight sets the conditioning, not the answer, because
the residual is consistent - the fit has more equations than unknowns and the correction it finds is
the one that makes them agree.

### What the measurement noise costs

The tables above are noise-free: the fit is handed the exact tool position, so what survives is the
model's own arithmetic. A tracker does not report the exact position - 0.2 mm and 0.05 degrees is a
good one, 1 mm and 0.2 degrees is a cheap one - so `calibrate --noise-mm 0.5 --noise-deg 0.1` puts
that noise on the calibration poses and reports what the fit cannot average away:

```bash
python3 -m armlab calibrate --deg 1 --poses 3 12 24 --iterations 3 --noise-mm 0.5 --noise-deg 0.1
```
```
| noise | poses | median after | worst after | rotation after |
| --- | --- | --- | --- | --- |
| 0.0 mm, 0.00 deg | 3 | 0.000 mm | 0.000 mm | 1.000 deg |
| 0.0 mm, 0.00 deg | 12 | 0.000 mm | 0.000 mm | 1.000 deg |
| 0.0 mm, 0.00 deg | 24 | 0.000 mm | 0.000 mm | 1.000 deg |
| 0.2 mm, 0.05 deg | 3 | 0.237 mm | 0.510 mm | 1.011 deg |
| 0.2 mm, 0.05 deg | 12 | 0.137 mm | 0.229 mm | 0.956 deg |
| 0.2 mm, 0.05 deg | 24 | 0.109 mm | 0.244 mm | 1.022 deg |
| 0.5 mm, 0.10 deg | 3 | 0.592 mm | 1.275 mm | 1.032 deg |
| 0.5 mm, 0.10 deg | 12 | 0.343 mm | 0.573 mm | 0.909 deg |
| 0.5 mm, 0.10 deg | 24 | 0.273 mm | 0.610 mm | 1.059 deg |
| 1.0 mm, 0.20 deg | 3 | 1.183 mm | 2.547 mm | 1.081 deg |
| 1.0 mm, 0.20 deg | 12 | 0.686 mm | 1.147 mm | 0.882 deg |
| 1.0 mm, 0.20 deg | 24 | 0.547 mm | 1.221 mm | 1.131 deg |
```

Two things follow. The first is that noise, not the arithmetic, is the floor of a real calibration:
at 0.2 mm the fit leaves 0.24 mm from three poses, and no amount of re-linearising takes that to
zero, because the measurement it is fitting does not contain the answer to that precision. The second
is that averaging works but sub-linearly: eight times the poses buys a factor of 2.2, not 2.8,
because the six offsets are not equally observable from a set of poses drawn at random and the badly
observed combinations keep their share of the noise. Twenty-four poses at 0.5 mm is about as good as
three poses at 0.2 mm, which is the trade a bench actually faces: a better tracker or a longer
calibration.

The rotation column does not move with noise at all - it sits at 1 degree, which is the wrist-roll
offset a position-only measurement cannot see - so noise and observability are separate problems and
this table only prices the first. `calibrate --pose` is what buys the second, and its own table above
is noise-free for the same reason this one is not.

### Does the path check's refine rule actually find the tight spot?

The path check samples a path, so a tight spot between two samples is invisible. `path --refine` splits
an interval until it is shorter than the clearance at its own ends, and the Limits say plainly that
this "bounds that gap rather than removing it - the bound is a heuristic on how fast clearance can
change, not a proof". `armlab refine` tests the heuristic against a sampling dense enough that the
sampling is not the question: the same random straight paths checked twice, once from six waypoints
with the rule on and once with 1200 samples.

```bash
python3 -m armlab refine
```
```
| path | points after refining | refined minimum clearance | dense minimum clearance | refined minus dense |
| ---: | ---: | ---: | ---: | ---: |
| 0 | 6 | 0.0745 m | 0.0745 m | +0.00000 m |
| 1 | 6 | 0.0975 m | 0.0974 m | +0.00005 m |
| 2 | 6 | 0.0915 m | 0.0914 m | +0.00008 m |
| 3 | 6 | 0.0647 m | 0.0647 m | +0.00000 m |
| 4 | 6 | 0.0552 m | 0.0552 m | +0.00000 m |
| 5 | 6 | 0.0718 m | 0.0718 m | +0.00000 m |
| 6 | 6 | 0.0856 m | 0.0856 m | +0.00000 m |
| 7 | 6 | 0.0851 m | 0.0845 m | +0.00062 m |
| 8 | 11 | 0.0626 m | 0.0621 m | +0.00045 m |
| 9 | 6 | 0.0801 m | 0.0800 m | +0.00011 m |
| 10 | 6 | 0.0402 m | 0.0402 m | +0.00000 m |
| 11 | 7 | 0.0412 m | 0.0412 m | +0.00000 m |
```

The refined check overstated the minimum clearance on one path in twelve by more than half a
millimetre, and its worst overstatement anywhere was 0.62 mm, on clearances between 40 and 100 mm.
That is well under a percent of the clearance, which is what makes the rule usable: a design margin of
a few millimetres swamps it. It is also not zero, and the two paths it came closest to missing are the
ones where the clearance changes fastest along the path, which is exactly the case the rule's own
wording warns about. A path designed to a millimetre of clearance is relying on the heuristic, and
this table is how much it is relying on it.

### What a bound on that gap costs, instead of a heuristic

The Limits say the refine rule "bounds that gap rather than removing it - the bound is a heuristic on
how fast clearance can change, not a proof". It does not have to be a heuristic. The clearance is a
Lipschitz function of the joint angles: a rotation about a joint moves any point downstream of it by
at most the angle times that point's distance from the joint, and no point is further from joint `j`
than the chain length below it. So the clearance can change by at most
`sum_j |dq_j| R_j` over an interval, with `R_j` the chain length from joint `j` to the tool plus the
largest capsule radius, doubled because both surfaces of a pair can move. That is a bound and not an
estimate, and it needs no assumption about the path.

```bash
python3 -c "from armlab import collision, path; import numpy as np; qs = path.line(np.array([0.3,-0.4,0.9,0.0,0.6,0.0]), np.array([0.8,0.2,1.3,0.5,1.0,0.4])); print(collision.path_clearance_bound_markdown(collision.path_clearance_bound(qs)))"
```
```
Over 101 poses the sampled clearances bottom out at 65.2 mm, and the largest change one
interval of this path can hide is 23.2 mm, so the clearance this path is guaranteed to keep
is 42.0 mm - at interval 99. That is a bound and not a heuristic: the clearance is Lipschitz
in the joint angles with the constants in `clearance_sensitivity`, so no interpolation
between the samples can be closer than the sampled value minus the interval's own bound. The
price is visible: the guarantee is 23.2 mm below the sampled minimum, where `path
--refine`'s heuristic error on this path was under a millimetre. A guarantee is worth what
it costs, and what it costs here is that much margin.
```

Twenty-three millimetres of margin for a guarantee, against 0.62 mm of measured error for the
heuristic, on the same arm and the same kind of path. That is the trade the Limits entry was
describing without pricing: the heuristic is twenty to forty times closer to the truth and carries no
guarantee at all, and the bound is exact and buys nothing until the clearance is worth that much
margin. A cell that can afford 25 mm of clearance should use the bound and stop arguing about
sampling; one that cannot is relying on a heuristic and should say so. The bound is deliberately
crude - `R_j` uses the chain length rather than the pose's own geometry, because a pose-dependent
version is no longer a constant of the arm - and it is the reason the number is large.

### What the linearised fit leaves behind

`calibrate` solves `dp = J(q) doff` once, about the configurations it was given. That is a first-order
answer, and the zero offsets this repository tests are 0.1 deg, where first order is plenty. A machine
that has had a joint off and re-zeroed badly is not at 0.1 deg, so `--iterations` re-linearises the fit
at the current estimate and solves for the remainder - Gauss-Newton, one Jacobian per calibration pose
per pass:

```bash
python3 -m armlab calibrate --deg 1 3 --poses 3 12 --iterations 3
```

| zero offset | poses | iterations | median before | median after | worst after |
| --- | --- | --- | --- | --- | --- |
| 1.00 deg | 3 | 0 | 12.450 mm | 0.243 mm | 0.448 mm |
| 1.00 deg | 3 | 3 | 12.450 mm | 0.000 mm | 0.000 mm |
| 1.00 deg | 12 | 0 | 12.450 mm | 0.039 mm | 0.077 mm |
| 1.00 deg | 12 | 3 | 12.450 mm | 0.000 mm | 0.000 mm |
| 3.00 deg | 3 | 0 | 37.260 mm | 2.215 mm | 4.060 mm |
| 3.00 deg | 3 | 3 | 37.260 mm | 0.000 mm | 0.000 mm |
| 3.00 deg | 12 | 0 | 37.260 mm | 0.335 mm | 0.623 mm |
| 3.00 deg | 12 | 3 | 37.260 mm | 0.000 mm | 0.000 mm |

Two things follow. The linearised answer is good enough for the offsets the rest of this README uses -
0.1 deg leaves 0.002 mm from three poses, which is the micron the tables quote - so nothing above
changes. But it is not good enough for a badly re-zeroed machine: at 3 deg and three poses the
linearised fit leaves 2.2 mm, which is the error the calibration was supposed to remove, and three
Gauss-Newton passes take it to the printed precision. The cost is arithmetic, not measurements: the
same poses, a Jacobian each per pass.

What iteration does not fix is what the fit never had: no measurement noise is added here, the offset
is the same magnitude on all six joints, and the poses are noise-free. So the iterated column is the
arithmetic floor of this method, not what a real tracker would leave behind.

## Following a path


A joint-space move is the easy question. A path is the hard one: the tool has to stay on a curve
in space, and the closed form hands back up to eight joint solutions for every pose on it, so two
neighbouring points can belong to different branches. Each point is therefore solved with the
previous joint vector as the preferred branch, which is what keeps the arm on one solution.

```bash
python3 -m armlab path --circle 0.28 0.0 0.40 0.08 --feed 0.05 --points 81 --margin 0.02
```

```
Circle: 81 points, 0.503 m, feed 0.05 m/s, 10.05 s, tool orientation seed

| what | value |
| --- | --- |
| max path error | 2.32e-16 m |
| unreachable points | 0 |
| largest joint step | 0.031 rad |
| branch stayed put | yes |
| joint speeds inside limits | yes |
| worst joint | 1 at 12% of its limit |
| tightest clearance | 151 mm (link2-link4 at point 41) |
| clear of the world | yes |
```

Four numbers now, four different questions. The clearance row is the new one: the same path is
checked against the capsule model at every point, so a path that is perfectly reachable and still
drags the forearm through the floor is reported as such.

```
$ python3 -m armlab path --line 0.08 0 -0.34 0.08 0 -0.20 --points 61 --margin 0.02
| unreachable points | 0 |
| tightest clearance | -105 mm (link3-floor at point 1) |
| clear of the world | no, 54 of 61 points inside the 20 mm margin |
```

Every point of that line is a pose the kinematics can solve and the joints can hold, and 54 of the 61
are inside the floor.

The tool orientation is a separate choice from the start configuration, and until now it was
neither: every path inherited whatever orientation the seed happened to be holding. `--down`
asks for the orientation the reach map is drawn in, so a path can be specified in the same frame
as the map rather than in an implicit one. It changes the answer, which is the point: the same
80 mm circle clears by 151 mm on the seed's orientation and by 105 mm with the tool pointing
straight down, and the header line now says which one was asked for. The circle above is clear with 130 mm to spare; a 50 mm circle at (0.10, 0,
-0.20), close to the base and low down, clears by 35 mm. Reach, torque and clearance are three
independent answers, and a path needs all three.

Three numbers, three different questions. The path error is at machine precision because the
closed form is exact and the pose asked for is the pose solved; anything larger would mean the
solver had drifted. The largest joint step says the branch never flipped: on an 80 mm circle the
biggest jump between neighbouring points is 0.031 rad, so the arm walks around the loop instead of
lurching to another solution. The speed column is the feed rate turned into joint motion, and it is
where a real path usually fails first.

That last one is worth a second look, because it is the only number here that a person can move:

| command | path | worst joint at that feed |
| --- | --- | --- |
| `--line ... --feed 0.1` | 0.269 m straight line | 18% of its limit |
| `--line ... --feed 0.5` | the same line | 90% |
| `--line ... --feed 1.0` | the same line | 180%, so the feed has to come down to 0.56 m/s |
| `--circle ... --feed 0.05` | 0.503 m loop | 12% |

<p align="center">
  <img src="results/path_follow.png" alt="left: the arm at three poses along an 80 mm circle, with the commanded path drawn at the wrist; right: joint speed used as a share of each joint's limit, all far below the limit at a 50 mm/s feed" width="880">
</p>

<p align="center">
  <sub>An 80 mm circle at 50 mm/s, solved point by point on one branch. The bars are the share of
  each joint's speed limit the feed rate uses: at this feed the path is nowhere near the limit,
  which is the point of the table above, where ten times the feed is.</sub>
</p>

A real move is rarely one line. `--waypoints` follows straight segments through a list of points and
reports each segment separately, which is the difference between "this move fails" and "the traverse
fails, the lift is fine":

```bash
python3 -m armlab path --waypoints 0.30 0 0.10 0.30 0 0.30 0.10 0 0.30 --points 11 --margin 0.01 --down
```

```
| segment | points | tightest clearance | blocked | unreachable | verdict |
| --- | --- | --- | --- | --- | --- |
| 1 | 1 to 11 | 98 mm | 0 | 0 | ok |
| 2 | 12 to 21 | 71 mm | 0 | 0 | ok |
```

The corner between two segments is one point, not two, so the joint step across it is checked like
any other step - a path that turns sharply shows up in the largest-joint-step row above, not as a
hidden discontinuity. The point counts index the same list the summary describes, so a failing
segment can be looked up in it.

A path that leaves the workspace is reported rather than clipped. A line from 0.30 m out to 0.62 m
on the same axis is out of reach for 38 of its 101 points, the maximum distance from the commanded
path is 0.108 m, and the joints are still returned for every point so the failure is visible in the
numbers instead of in an exception.
## Can it move there, or only touch it

The reach map answers for one pose at a time: some branch of the arm can hold that pose. That is not
the same as the tool being able to move there. A stroke needs every point along it solvable inside
the joint limits, on one branch, clear of the floor and of the arm, and slow enough for the feed
rate, and each of those fails differently. `armlab sweep` puts a 150 mm vertical stroke at every
point of the slice and classifies each one by the first thing that stops it.

```bash
python3 -m armlab sweep --nx 49 --nz 31
python3 -m armlab encoder    # what the encoder count size costs at the tool
python3 -m armlab offsets    # what a wrong joint zero costs at the tool
```

```
A 150 mm vertical stroke at every point of the 49 by 31 slice at y=0, 10 mm margin, feed 0.10 m/s:

| what | strokes | share |
| --- | --- | --- |
| the whole slice | 1519 | 100% |
| stopped: unreachable | 1041 | 68.5% |
| stopped: collision | 52 | 3.4% |
| stopped: branch | 12 | 0.8% |
| stopped: speed | 0 | 0.0% |
| executed end to end | 414 | 27.3% |
```

Of the 478 strokes that have a reachable start, 414 run to the end: **86.6%**. The other 64 are lost
to the path layer rather than to the workspace, so on this slice "reachable" overstates the cell by
about an eighth. Twelve of them are branch failures: the closed form hands back a different solution
partway up the stroke and the arm would lurch to it. Fifty-two are clearance failures, and they sit
where the map says they should, under the pedestal plane and around the base.

| stroke length | runs to the end, whole slice | of the reachable starts |
| --- | --- | --- |
| 50 mm | 33.8% | 88.9% |
| 150 mm | 27.3% | 86.6% |
| 250 mm | 21.1% | 83.6% |
| 350 mm | 15.7% | 81.3% |

Length costs the workspace far more than it costs the path: over seven times the stroke the
reachable-start fraction falls eight points while the whole-slice fraction more than halves. A cell
designer moving to shorter strokes buys workspace, not path robustness.

<p align="center">
  <img src="results/path_sweep.png" alt="left: a vertical slice at y=0, coloured by whether a 150 mm vertical stroke can be made from each point, with unreachable, collision and branch failures separated; right: the fraction of strokes that run to the end against stroke length, for the whole slice and for the reachable starts" width="900">
</p>

The fourth failure mode is the one the geometry cannot explain. At 0.10 m/s nothing in the slice is
speed-limited, so the map above shows a blank where that failure would be; raising the feed fills it
in.

```bash
python3 -m armlab sweep --feed-sweep
```

```
| feed | executed | stopped: speed | of the reachable strokes, lost to speed |
| --- | --- | --- | --- |
| 0.10 m/s | 414 | 0 | 0.0% |
| 0.25 m/s | 397 | 17 | 3.6% |
| 0.45 m/s | 343 | 71 | 14.9% |
| 0.60 m/s | 236 | 178 | 37.2% |
```

The first row is the map's own number, because it is the same grid at the same feed. Reach, clearance
and branch continuity do not move across the four rows, and that they stay put is the check that the
feed is entering the model only where it should. At 0.6 m/s a third of the strokes that have
somewhere to start from are moving faster than their joints can follow, so the slice's usable volume
shrinks with the feed even though the workspace does not. The fastest feed here that keeps the
speed-limited share under 5% is 0.25 m/s, two and a half times the 0.10 m/s used above.

A stroke that leaves the workspace is the common case here, and it used to be the slow one: the
solver fell back to 200 damped iterations for a pose that the closed form had already proved
unreachable. `ik.solve(..., numeric_fallback=False)` skips that, which is what makes a 1519-stroke
sweep take six seconds instead of minutes. The verdict is the same either way, and a test pins that.


### The slice with the bench in it

The sweep above runs against the floor, and the stroke it places starts wherever the grid puts it -
including below the top of any table the arm is bolted to. `--table-half` and `--table-top` put the
same slab in this check as in the pose and path checks, so all three are about the same cell:

```bash
python3 -m armlab sweep --nx 49 --nz 31 --table-half 0.45 --table-top -0.05
```

```
A 150 mm vertical stroke at every point of the 49 by 31 slice at y=0, 10 mm margin, feed 0.10 m/s:

| what | strokes | share |
| --- | --- | --- |
| the whole slice | 1519 | 100% |
| stopped: unreachable | 1041 | 68.5% |
| stopped: collision | 288 | 19.0% |
| stopped: branch | 2 | 0.1% |
| stopped: speed | 0 | 0.0% |
| executed end to end | 188 | 12.4% |
| table in the world | half extent 0.45 m, top at -0.05 m |

Of the 478 strokes that have a reachable start, 188 run to the end: 39.3%. The other 290 are lost to the path layer, not to the workspace - a point can be reachable and still not be somewhere the tool can move.

Each stroke is solved point by point on the branch nearest the previous point, so a stroke that jumps branch is reported as a branch failure rather than quietly taking the other solution. Unreachable poses are answered by the closed form alone: the numeric fallback cannot reach a pose that is outside the workspace, and it costs two orders of magnitude more.
```

Without the table the same grid executes 414 strokes, 27.3% of the slice, and only 52 are stopped by
a collision. With a 0.45 m bench whose top is 50 mm below the base joint, 188 execute and 288 are
stopped by one: the bench takes out more than half of the strokes the floor-only slice says the tool
can move in, and it does it in the collision column rather than by making anything unreachable. The
reachability count does not move at all, which is the point - a stroke that ends up inside the table
is still a stroke the arm can reach.


### The map is one orientation

Every reach number above is the tool pointing straight down. That is a slice, and the Limits have
always said so; `reach --pitches` measures how much the sentence is worth. Same window, same solver,
the tool pitched about the world y axis:

```bash
python3 -m armlab reach --n 21 --pitches 0 30 60 90
```

```
| tool pitch | tool axis | reachable | of that, collision free | still reachable at 0 deg |
| --- | --- | --- | --- | --- |
| 0 deg | (0.00, 0.00, -1.00) | 35.5% | 31.2% | 100.0% |
| 30 deg | (-0.50, 0.00, -0.87) | 35.9% | 31.6% | 93.9% |
| 60 deg | (-0.87, 0.00, -0.50) | 39.0% | 34.6% | 92.7% |
| 90 deg | (-1.00, 0.00, -0.00) | 38.5% | 35.5% | 89.0% |

The same 1.50 by 1.35 m window, the same solver, the tool pitched about the world y axis.
Straight down reaches 35.5% of the window; at 90 deg it reaches 38.5%, and 89.0% of the
cells that were reachable facing down are still reachable. So the map is not the workspace:
it is one slice of it, and a tool that has to arrive at an angle sees a different one.
```

Pitching the tool does not shrink the reachable set, it moves it: the window gains cells and loses
others, and at 90 degrees 89.0% of the down-facing cells survive while the total is larger. So the
37.0% in the map above is a statement about one tool orientation - and on this coarser grid the same
orientation reads 35.5%, which is the grid, not the arm - and a task that has to arrive at an angle
needs its own map rather than a discount on this one.

### Does the table need a thickness?

The table is a solid block in every number above: the model treats everything below its top surface,
inside its footprint, as occupied. A real bench is a slab, and the arm could in principle reach under
it. `collide --thickness-sweep` puts a thickness under the top surface and runs the same pose sweep
against both worlds, over a range of bench sizes:

```bash
python3 -m armlab collide --thickness-sweep
```

```
| bench half | solid table | 20 mm slab | poses freed |
| --- | --- | --- | --- |
| 0.15 m | 1071 (53.5%) | 1073 (53.6%) | 2 |
| 0.20 m | 1030 (51.5%) | 1030 (51.5%) | 0 |
| 0.25 m | 989 (49.5%) | 989 (49.5%) | 0 |
| 0.30 m | 966 (48.3%) | 966 (48.3%) | 0 |
| 0.45 m | 946 (47.3%) | 946 (47.3%) | 0 |

A table with a thickness under its top surface, against the solid block every earlier number
was computed with. The slab frees 2 poses over the whole range of bench sizes, and its best
case is 2 of 2000 at a 0.15 m half extent. The arm cannot get under a bench whose top is
below its base: a link that reaches below the top surface is either outside the footprint or
passing through the slab, and coming in from outside and back under needs more reach than
this arm has. So the half-space model was not costing anything here, and the caveat in the
Limits can say that with a number instead of a maybe.
```

The slab frees two poses out of 2000, and only at the smallest bench. The arm cannot get under a
bench whose top is below its base: a link that reaches below the top surface is either outside the
footprint or passing through the slab, and going out and back under needs more reach than this arm
has. So the half-space model was not costing anything, and that is now a measurement rather than a
caveat.

## What a move costs

Holding still is half the question. The other half is what the motors pay while the arm moves, and
that needs three more terms: the mass matrix, the velocity term, and the two together with gravity.

```bash
python3 -m armlab dyn --move 0 0 0 0 0 0 0.6 -0.5 0.7 0.4 -0.3 0.5
python3 -m armlab timing 0 0 0 0 0 0   0.6 -0.5 0.7 0.4 -0.3 0.5 --torque --payload 1.2 --friction 0.02 --friction-viscous 0.01
```

```
Duration 0.467 s on the trapezoidal profile, 101 samples.

joint   peak torque   limit   usage
  1         2.369   12.000     19.7%
  2         5.521   12.000     46.0%
  3         1.553    6.000     25.9%
  4         0.010    1.200      0.8%
  5         0.022    1.200      1.9%
  6         0.000    1.200      0.0%
```

The mass matrix is the sum of `J_v^T m J_v` over the centres of mass and `J_w^T (R I R^T) J_w` over
the links' own inertia, so the wrist joints stop being free: as point masses they cost nothing, and
a link spinning about its own axis is exactly what a point mass cannot describe. The velocity term
is not derived separately. It is read off the Christoffel symbols of the mass matrix by central
differences, which means the energy bookkeeping is consistent with the mass matrix by construction
rather than by a second derivation that could disagree with the first.

That consistency is what the tests check, and it is the only reason to trust any of the numbers
above. With no torque applied at all, `M qdd = -C qd + gravity` has to conserve energy: the total
drifts by 0.84% of the starting value at a 2 ms step over a 0.3 s swing, and halving the step
halves the drift, which is what a consistent model integrated with a first-order scheme looks like. The
static case has to reduce to the gravity torque, which it does to 1e-12. And with the link inertia
switched off, the kinetic energy from `M` has to equal `0.5 m |dp/dt|^2` summed over the centres of
mass with the velocity differenced directly, which it does to 1e-6.

<p align="center">
  <img src="results/dyn_move.png" alt="joint torque against time for joints 1, 2 and 3 along a 0.47 s move, with each joint's torque limit as a dotted line: joint 2 peaks at 5.5 N*m against a 12 N*m limit" width="860">
</p>

<p align="center">
  <sub>One move, 0.47 s, from the zero pose to a reach. Solid is the torque the inverse dynamics
  asks for, dotted is each joint's limit. Joint 2 peaks at 5.5 N*m against a 12 N*m limit, and the
  plateaus are the three phases of the trapezoidal profile: accelerate, cruise, decelerate.</sub>
</p>

The number that matters is the gap between this and the statics table. Walk the same path over 15 s
and the peak on joint 2 is 4.5 N*m, all of it gravity; at 0.47 s the peak is 5.5 N*m, so a fifth of
the shoulder torque on this move is the arm's own inertia rather than its weight. That is the part
statics cannot see, and it is the part that grows if the move is made faster.

## The arm as a file another tool can load

Everything above is this repository's own geometry and its own solver. To use the arm somewhere
else it has to leave in a format that software already reads, so `python3 -m armlab urdf` prints
the same six-joint chain as a URDF, and `--out arm.urdf` writes it. The export is not trusted: the
test parses the file, composes its joints in document order and compares the tool pose against
`robot.forward` on six random joint vectors, which is how a URDF that is merely plausible gets
caught. It currently agrees exactly.

```bash
python3 -m armlab urdf --out arm.urdf --check-q 0.3 -0.4 0.7 1.1 -0.5 0.2
```

`--check-q` prints the worst difference between the file's own chain and the model's forward
kinematics (0.00e+00 here). The joint limits in the file are the ones in `robot.LIMITS`, written at
full precision rather than rounded to millimetres of angle, and each joint carries the torque limit
from `dynamics.TORQUE_LIMITS` as its effort and the speed limit from `timing.VMAX` as its velocity.
Those were zeros, which every loader reads as a joint that cannot be driven at all: the file
described the right geometry and a robot that could not move. A test now holds all three columns to
the constants, and the file was loaded with an outside parser (yourdfpy, not part of this
repository's tests): it reads the same limits, and its tool frame at
`q = (0.3, -0.4, 0.7, 1.1, -0.5, 0.2)` matches `robot.forward` to 1.1e-16.

Each link now carries an inertial too, and it is the one this package already uses rather than a new
invention: the mass from `dynamics.MASSES`, the centre of mass at the point `dynamics.com_points`
puts it, and the tensor `dynamics` integrates. The test measures the centre of mass in each link's
own frame from `robot.frames` instead of reading back the table that wrote it, so a wrong offset is
caught. The one place the file is not the model is the moment about each long link's own axis: the
model makes it zero, which is a singular tensor that most loaders reject, so the file gives that
axis what a cylinder of the same mass and the collision radius would have. Both transverse moments
are the model's, exactly. Meshes and collision geometry are still absent: there is nothing measured
to put in them.

The file can also carry the friction this package now models. URDF has a place for exactly two of
those numbers on a joint, `<dynamics damping= friction=>` in N*m per rad/s and N*m, and
`urdf --friction 0.02 --friction-viscous 0.01` writes them from the same fractions the torque check
uses, so the file and the analysis describe the same arm. It is off by default, and a test holds
each joint's two numbers to its own effort limit and re-checks that the chain still lands where
forward kinematics says.

### A bundle that shares length, which is the coupling the looped cable cannot produce

The cable section above ends with the Limits' own sentence: a bundle that shares length between joints
would couple them and is still absent. `armlab cable --shared` puts one in. A loop anchored on the far
side of one joint and following the next only flexes by the *relative* angle, so a shared loop costs
`r |q_i - q_j|` where two separate loops cost `r_i |q_i| + r_j |q_j|`, and the constraint stops being a
box: it becomes a parallelogram.

<!-- shared:start -->
| cable slack | j4 with j5 at -3.14 rad | at 0 | at +3.14 rad | spread | shared at 0.020 m, j4 at 0 | looped, for comparison |
| ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 5% | 0% | 27% | 0% | 27 points | 41% | 37% and 27% |
| 10% | 0% | 51% | 0% | 51 points | 85% | 71% and 56% |
| 20% | 22% | 100% | 22% | 78 points | 100% | 100% and 100% |
| 50% | 95% | 100% | 95% | 5 points | 100% | 100% and 100% |

One loop shared by joints 4 and 5 costs r |q4 - q5| instead of r_i |q4| + r_j |q5|, so the
constraint is on a difference and the box becomes a parallelogram: at 5% of slack j4 keeps
0% of its range with j5 at its negative limit, 27% with j5 at zero and 0% with j5 at its
positive limit. The looped cable keeps the same 37% wherever the partner is, because a sum
of absolute values cannot see it. That is the coupling the Limits said was still absent, and
it is a property of the routing rather than of the arm. Whether the shared bundle also costs
range depends on the loop it needs: a loop that has to span both joint bodies (0.035 m here)
gives j4 27% at the tightest slack against the looped 37%, while the same bundle at 0.020 m
- the radius of the smaller loop it replaces - gives 41%, which is more than either. The
coupling is free only if the shared loop can be that small.
<!-- shared:end -->

That is coupling, and it is the shape the box-usage table reports for self-collision: a joint's usable
range depends on where its partner is, and at 5% of slack the wrist roll has none of its range with the
partner at either limit while keeping 27% of it with the partner at zero. The looped model in the
section above gives the same 37% wherever the partner is, which is why the Limits could say a looped
cable cannot be the coupling they measure - and this one can.

Whether the shared bundle also costs range is a second question, and the sixth column answers it. A
loop that has to span both joint bodies, 0.035 m here, gives the wrist roll 27% at the tightest slack
against the looped model's 37%: the coupling is paid for. The same bundle at 0.020 m - the radius of
the smaller loop it replaces - gives 41%, more than either. So a shared loop buys range only if it can
be as small as the loop it replaces, and the coupling itself is free; what costs is the loop's size.
That is a routing decision, and it is the one the Limits' sentence about bundles was pointing at.

### One bundle over more than two joints, which is what a harness actually is

The pair above is the smallest shared bundle. A real harness is one run of cable along the arm, and a
loop that spans a group of joints costs the *spread* of the group's angles rather than the sum of them:
turning the whole group together is free, and turning one joint against the rest costs the difference.
`cable.bundle_sweep` prices that for a pair, a triple and the whole wrist chain, at four slacks:

```bash
python3 -c "from armlab import cable; print(cable.bundle_markdown(cable.bundle_sweep()))"
```
```
| bundle spans | slack | window | joint-space box allowed | j0 | j1 | j2 | j3 | j4 | j5 | worst | mean |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| j4-j5 | 5% | 29 deg | 16.2% | - | - | - | - | 100% | 80% | 80% | 90% |
| j4-j5 | 10% | 57 deg | 31.7% | - | - | - | - | 100% | 95% | 95% | 98% |
| j4-j5 | 20% | 115 deg | 60.9% | - | - | - | - | 100% | 100% | 100% | 100% |
| j4-j5 | 50% | 286 deg | 99.9% | - | - | - | - | 100% | 100% | 100% | 100% |
| j3-j4-j5 | 5% | 29 deg | 2.0% | - | - | - | 80% | 100% | 80% | 80% | 86% |
| j3-j4-j5 | 10% | 57 deg | 7.8% | - | - | - | 95% | 100% | 95% | 95% | 97% |
| j3-j4-j5 | 20% | 115 deg | 28.5% | - | - | - | 100% | 100% | 100% | 100% | 100% |
| j3-j4-j5 | 50% | 286 deg | 95.7% | - | - | - | 100% | 100% | 100% | 100% | 100% |
| j2-j3-j4-j5 | 5% | 29 deg | 0.2% | - | - | 96% | 80% | 100% | 80% | 80% | 89% |
| j2-j3-j4-j5 | 10% | 57 deg | 1.8% | - | - | 100% | 95% | 100% | 95% | 95% | 98% |
| j2-j3-j4-j5 | 20% | 115 deg | 13.6% | - | - | 100% | 100% | 100% | 100% | 100% | 100% |
| j2-j3-j4-j5 | 50% | 286 deg | 92.8% | - | - | 100% | 100% | 100% | 100% | 100% | 100% |
```

Two of those columns disagree, and the disagreement is the finding. The per-joint columns are
optimistic, because they let the rest of the group sit wherever it helps: j2 keeps 96% of its range in
a four-joint bundle at 5% of slack, and j4 keeps 100%, because both can lean on a partner narrower than
they are. The joint-space column asks the question a cell actually asks - of the whole box the group
could be asked to occupy, how much does the bundle allow - and it compounds: 16.2% for a pair at 5% of
slack, 2.0% for three joints, 0.2% for four. An order of magnitude goes with each joint the bundle
spans, because the constraint is on one spread and every joint added multiplies the space that spread
has to cover.

So a harness that shares one loop across the wrist chain is not the pair in the section above with one
more joint on it: it costs the group nine tenths of its box per joint added, at a slack a real harness
would call generous. The routing drawing decides, and this is the shape of the answer it has to
produce.

### Which link's mass the answer depends on

The mass section scales every link together, which is the easy mistake to analyse and not the likely
one: a real error is one link machined from the wrong stock, not all five wrong by the same factor.
`mass_pattern_case` moves one link's mass at a time and re-times the same move.

```bash
python3 -c "from armlab import bench; print(bench.mass_pattern_markdown(bench.mass_pattern_case()))"
```
```
| link scaled | scale | move time | peak torque usage | against the assumed masses |
| :--- | ---: | ---: | ---: | ---: |
| link 1 | 0.5x | 0.467 s | 0.46 | +0.0% |
| link 1 | 1.5x | 0.467 s | 0.46 | +0.0% |
| link 2 | 0.5x | 0.467 s | 0.40 | -12.8% |
| link 2 | 1.5x | 0.467 s | 0.52 | +12.8% |
| link 3 | 0.5x | 0.467 s | 0.37 | -19.1% |
| link 3 | 1.5x | 0.467 s | 0.55 | +19.1% |
| link 4 | 0.5x | 0.467 s | 0.41 | -11.9% |
| link 4 | 1.5x | 0.467 s | 0.51 | +11.9% |
| link 5 | 0.5x | 0.467 s | 0.43 | -6.2% |
| link 5 | 1.5x | 0.467 s | 0.49 | +6.2% |
| every link | 0.5x | 0.467 s | 0.23 | -50.0% |
| every link | 1.5x | 0.467 s | 0.69 | +50.0% |
```

Making one link half again as heavy costs at most 19.1% of the peak torque usage, on link 3, and
nothing at all on link 1 - it turns about its own axis and never has to accelerate itself. The five
rows add up to exactly the uniform 50.0%, because at a fixed trajectory the torque is linear in the
masses. So the uniform scale is not a stand-in for the worst case: it is the sum, and each link's
share is its own weight in the answer. The reading for a design is the split rather than the total -
link 3 carries 38% of it and is the one to weigh; link 1 is the one that can be guessed.

## What the shape of the motor curve is worth

The Limits said `--motor-curve` uses stall torque = the joint limit and no-load speed = the speed
limit, that "both are assumptions", and that "they are the most favourable curve the limits allow, so
the time it reports is a floor". The endpoints are the generous part and that is true of them. The
*shape* is not: a straight line from stall to no-load is one curve among several, and a real drive
holds torque to a corner speed and constant power above it, which at the same two endpoints is more
torque at every speed between. `motor["corner_frac"]` is that corner as a fraction of the no-load
speed, and `armlab motor-shape` runs the standard move against it:

```bash
python3 -m armlab motor-shape
```
```
| motor curve | time scale | move time | against the straight line |
| --- | ---: | ---: | ---: |
| straight line to no-load | 1.564 | 0.964 s | 100.0% |
| corner at 0.2 of no-load | 1.800 | 1.110 s | 115.1% |
| corner at 0.4 of no-load | 1.054 | 0.650 s | 67.4% |
| corner at 0.6 of no-load | 1.000 | 0.617 s | 63.9% |
| corner at 0.8 of no-load | 1.000 | 0.617 s | 63.9% |
| corner at 1.0 of no-load | 1.000 | 0.617 s | 63.9% |
```

The straight line needs the move slowed to 1.564 times the speed-limited time, 0.964 s. A knee at 0.4
of no-load fits the move at the speed-limited time itself, 0.617 s - 36 percent faster, not slower -
and from 0.6 upward the corner is past anything the move asks for and the curve is the flat one. Only
a drive that gives its torque up early is worse than the line: a corner at 0.2 of no-load takes
1.110 s, 15 percent slower.

So the straight line is neither a floor nor the most favourable curve: the shape is worth -36 to +15
percent of the move time at fixed endpoints, and the honest statement about the line is that it is one
curve, and the time it reports is a number about that curve. The default is still the line, so every
table published before this section stands.

### Whether slowing the move can buy a duty cycle at all

The thermal sections answer how often this move may run. The planner's question is the other
direction - a task needs a duty cycle, so how slow does the move have to be - and the Limits say it is
not answered: "there is still no thermal limit in the dynamics itself". It is answerable, and the
answer is mostly no, for a reason that is in the torque's two halves. The inertial part falls as the
square of the speed; the gravity part does not fall at all. A move run arbitrarily slowly still holds
the payload up, so the mean square has a floor and the duty cycle has a ceiling that no amount of
slowing reaches.

The floor is measured rather than argued: the same trajectory run at a speed so low the inertial
torque is nothing, which leaves the gravity torque on its own.

```bash
python3 -m armlab thermal --duty-floor
```
```
| payload | RMS at the timed move | peak | duty it allows | RMS holding it still | the duty that floor allows | what slowing the move buys |
| ---: | ---: | ---: | ---: | ---: | ---: | --- |
| 0.0 kg | 38% | 46% | 7.08 | 36% | 7.60 | 1.1x |
| 0.5 kg | 61% | 74% | 2.71 | 58% | 2.93 | 1.1x |
| 1.0 kg | 84% | 103% | 1.42 | 80% | 1.54 | 1.1x |
| 1.5 kg | 107% | 131% | 0.87 | 103% | 0.95 | 1.1x |
| 2.0 kg | 130% | 160% | 0.59 | 125% | 0.64 | 1.1x |

The first row is the control: at no payload the timed move's RMS is 38%, which is the
thermal section's own number for this move, and it allows a duty of 7.08 - the move is not
the problem. Slowing the move helps only where the acceleration is what breaks the limit. It
is not, at any payload in this table: holding the arm and its load still is 36% of the joint
limit at no payload and 125% at 2.0 kg, so the duty a very slow move allows is 0.64 at 2.0
kg against 0.59 for the timed one - the planner can buy 1.1 times the duty by making the
move infinitely slow, and no more. That is the thermal limit the dynamics cannot have: a
payload the arm can only just hold has no duty cycle that makes it continuous, because the
torque is the weight and the weight does not care how fast the arm moves.
```

The first row is the control, and it ties this table to the one above: at no payload the timed move's
RMS is 38%, which is the thermal section's own number for the same move. Slowing it buys 1.1 times the
duty and no more. Every payload in the table behaves the same way, and at 1.5 kg and above the ceiling
is below 1.0, which is the whole finding: a payload the arm can only just hold has no duty cycle that
makes it continuous, because the torque that breaks the limit is the weight and the weight does not
care how fast the arm moves. What a planner can do about it is change the pose or the payload, not the
speed - and the park search above is the pose half of that.

## An offset wrist, which the closed form cannot have

The Limits say the closed form depends on the spherical wrist and that an arm with an offset wrist
needs a different derivation. This prices the assumption rather than restating it: the arm is given a
translation along the fourth axis - the wrist axes no longer meet at a point - a pose is built from a
known joint vector, and the closed form is asked for that pose as though nothing had changed.

```bash
python3 -c "from armlab import bench; print(bench.offset_wrist_markdown(bench.offset_wrist_rows()))"
```
```
<!-- offset-wrist:start -->
| wrist offset (mm) | poses the closed form answers | worst tool error (mm) | error / offset | `solve_numeric`'s error (mm) |
| ---: | :---: | ---: | ---: | ---: |
| 0 | 3/3 | 0.00 | - | 0.00 |
| 2 | 3/3 | 2.00 | 1.000000 | 2.00 |
| 5 | 3/3 | 5.00 | 1.000000 | 5.00 |
| 10 | 3/3 | 10.00 | 1.000000 | 10.00 |
| 15 | 2/3 | 15.00 | 1.000000 | 15.00 |
| 20 | 1/3 | 20.00 | 1.000000 | 20.00 |

The control is the first row: at zero offset the closed form is exact to the last digit and
returns 8 solutions on every pose, which is what every number in this file rests on. Give
the wrist an offset and the answer is wrong by exactly the offset - 1.000000 times it on all
three poses at every offset where a solution exists - because the spherical solver places
the wrist centre correctly and then puts the tool a distance `d` from where it belongs. That
is a property of the derivation rather than of this arm: the closed form solves for the
wrist centre, and an offset moves the tool without moving the centre.

The second thing the table says is worse than a wrong answer: past 15 mm of offset the
closed form stops answering on some poses entirely - no joint vector satisfies the pose it
was given - so a caller that checks for `None` and a caller that does not are both wrong,
one silently and one loudly. And the numeric path is not a way out: `solve_numeric` fits the
same spherical model, so its answer is displaced by the same `d`, which is why its column is
the offset to two decimals rather than zero. An offset wrist needs a different derivation
for both paths, which is what the Limits say and what this table now measures.
<!-- offset-wrist:end -->
```

## Limits

- **The pd+gravity peak error is reproducible to about 0.03%, not to its last printed digit.** That
  loop saturates, so a last-bit difference in the integration moves the peak: 139.602 mm for the
  10 Hz row on one machine and 139.635 mm on a CI runner. The computed-torque rows are bit-identical
  everywhere they have been run. The checks hold the first to a tenth of a millimetre and the second
  to a hundredth, and CI is what says both still hold.
- **Geometry, not hardware.** Link lengths are round numbers in the range of a small industrial arm.
  Nothing here was measured from a real machine, and the closed form depends on the spherical wrist:
  an arm with an offset wrist (a UR5, say) needs a different derivation.
- **Dynamics, with assumed friction and an assumed gearbox.** The mass matrix, the velocity term and gravity
  are there, so a move's torque can be checked against the limits and `timing --torque` reports the
  time scale at which a move fits them. `--friction` and `--friction-viscous` add Coulomb and
  viscous friction sized against each joint's own limit, off by default: they are assumptions, and
  on the move above 2% of the limit costs 16% more time, 5% costs 69%. `--motor-curve` makes the available torque fall with joint speed,
  the way a real motor's does, using stall torque = the joint limit and no-load speed = the speed
  limit: both are assumptions, and they are the generous end of what the limits allow - but the
  *shape* is not, and the section above prices it: at the same two endpoints a constant-power knee
  at 0.4 of no-load fits the standard move at the speed-limited time, 0.617 s, against the straight
  line's 0.964 s, while a knee at 0.2 of no-load is 15 percent slower still. So the line is one curve
  among several, worth -36 to +15 percent of the move time, and the time it reports is a number about
  that curve rather than a floor. The gearbox is a knob rather than an absence: `armlab gearbox` puts the
  rotor's inertia through the reduction (N^2 on the diagonal) and the mesh's efficiency into the
  torque, both assumed, and on the move above a 50:1 gearbox with a 0.0001 kg m^2 rotor takes it from
  1.66 to 2.33 times the speed-limited time while an 85% mesh cannot be paid for at any pace. The
  thermal limit is now a statement about the move as well as about its repetition (`duty_floor_rows`,
  `armlab thermal --duty-floor`, the section above): slowing a move buys 1.1 times the duty at best,
  because the torque that breaks the limit is the payload's weight rather than its acceleration, so a
  payload at 1.5 kg and above has no duty cycle that makes it continuous. `thermal` still prices it
  separately from the dynamics, with both constants assumed - the controller section closes a loop but only against this same model, and the friction terms are not measured either. The mismatch is priced in its own section (`bench.payload_mismatch`): a payload the controller has not been told about, 0.5 kg, moves the tool 175 mm further from the plan under PD with gravity and 84 mm under computed torque, and the torque usage goes down rather than up because an arm that is drooping never reaches the pose the plan assumes. A model-based law is only as good as its mass estimate, and the estimate is a control parameter rather than a CAD detail.
  A move that fits is not yet a move a real drive can track.
- **The inertias are as assumed as the masses, and the section above prices how much that matters.**
  Each link is a slender rod of its own length about its centre of mass, and the two wrist bodies are
  lumps; nothing was measured. The section above splits the assumption link by link: the five rows
  add up to the uniform scale exactly, because the torque is linear in the masses at a fixed
  trajectory, and the shares are 0% on link 1, 12.8% on link 2, 19.1% on link 3, 11.9% on link 4 and
  6.2% on link 5. Scaling every mass together leaves the timing of the standard move
  unchanged up to 2x and only costs time at 2.4x, where the elbow reaches its torque limit - so the
  assumption is not load-bearing for that move, and the peak usage, which does move, is the number to
  watch.
- **Collision is capsules and one plane.** Link radii are assumed, the world is a single floor at
  the pedestal height, plus a table slab if you ask for one (`--table-half`, `--table-top`), and
  nothing else: no fixtures and no cable. The slab is solid below its top surface unless you give it a
  thickness (`collide --table-thickness`), and the difference is measured: a 20 mm slab frees two
  poses out of 2000 over bench half extents from 0.15 m to 0.45 m, because this arm cannot reach under
  a bench it is bolted through. A table
  costs a quarter to a third of the poses the floor-only model calls clear (75.5% to 48.1% at a
  0.45 m half extent), so the single-plane numbers are answers about an arm in an empty room. The reach map
  shades the cells the capsules cannot occupy, so the 9.3% is only as good as those radii, and
  halving them moves the number (the sweep in `armlab collide --sweep` reports both). The path check
  uses the same capsules at every waypoint, so it inherits the same assumption, and it takes the
  table too (`path --table-half`, `--table-top`): on a 0.2 m line above a bench 20 mm below the base
  plane, a path the floor-only check calls clear is inside the table at 35 of its 41 points. The
  reach-and-stroke sweep takes the same slab (`sweep --table-half`, `--table-top`), and there it
  removes more than half of the strokes the floor-only slice executes: 414 of 1519 down to 188. It samples the path,
  so a gap between samples is a place a collision could hide; `path --refine` splits until every
  interval is shorter than its own clearance, which bounds that gap rather than removing it - the
  bound is a heuristic on how fast clearance can change, not a proof. `armlab refine` measures the
  heuristic against a 1200-sample path: it overstated the minimum clearance on one path in twelve by
  0.62 mm, on clearances of 40 to 100 mm, so a design margin of a few millimetres covers it and a
  one-millimetre margin does not.
- **Box limits.** Real limits are not independent boxes; they are coupled by cable routing and
  self-collision. `collide --box-usage` measures the second half: with the other five joints at a
  pose the arm can be in, the shoulder keeps 79% of its own range and the elbow 82%, while the base
  and the two wrist rolls keep 100% because turning the whole arm never closes a gap. Cable routing
  is now modelled in the only form that needs no harness drawing: one service loop per joint, which
  costs `sum r_i |q_i|` and is therefore a scaled box - at 5% of slack the tightest joint keeps 12% of
  its range, at 20% the mean is 71%. A looped cable cannot produce the coupling the box-usage sweep
  measures, so that coupling is the arm's own geometry. A bundle that shares length between joints does
  couple them, and it is modelled now: one shared loop costs `r |q_i - q_j|`, so at 5% of slack the
  wrist roll keeps 0% of its range with its partner at either limit and 27% with the partner at zero.
  The shared loop is one loop at one radius between one pair, and a bundle can span a group
  (`cable.bundle_sweep`, the section above): the cost is then the group's spread, and the joint-space box
  it allows falls by an order of magnitude with each joint added - 16.2% for a pair at 5% of slack, 2.0%
  for three, 0.2% for four. Where a real harness shares is a routing drawing, and this package does not
  draw it.
- **The reachability slice is a slice.** One orientation, one plane. `reach --pitches` measures what
  that costs: pitching the tool 90 degrees about the y axis keeps 89.0% of the down-facing cells and
  reaches 38.5% of the window against 35.5%, so the map moves rather than shrinks. A task that has to
  arrive at an angle needs its own map.
- **Timing is one machine, one run.** The closed-form figure is per solve of all eight branches; the
  numeric figure includes the line search. The ratio is what matters, not the absolute numbers. The trapezoid the timing table quotes is the
  fastest a rest-to-rest move can be under a speed and acceleration limit; `smooth` prices the jerk
  limit on top (0.467 s as a trapezoid, 0.529 s at 320 rad/s3 of jerk, 1.171 s at 40).
- **Joint zero offsets are a bias, not noise.** `armlab offsets` prices them (1.24 mm median at
  0.1 degrees on every joint). `--joint` reports orientation as well as position, and `armlab
  calibrate` prices what measuring the tool at a few poses buys back: 1.24 mm to 2 um from three
  poses, with the wrist-roll component left in because position cannot see it. `calibrate --pose`
  prices the same measurement taken as a 6-D pose instead of a point: the wrist-roll offset comes back
  to 0.0004 deg from three poses. The fit solves the linearised relation once by default and can
  re-linearise it (`calibrate --iterations`, which takes a 3 deg zero offset from 2.2 mm to the printed
  precision on three poses). Every table here gives all six joints the same offset magnitude, and the
  section above measures whether that pattern is a best case or a worst one: it is neither. The pattern
  does not reach the answer at all - equal and independent offsets both come back to 0.002 mm in the
  arithmetic and 0.284 mm at 0.2 mm of tracker noise from three poses - and the equal-magnitude arm is
  the larger of the two before calibration, 0.736 mm against 0.634. What limits these tables is the
  measurement, not the pattern. Noise is the other half and it is measured
  now: `calibrate --noise-mm --noise-deg` puts tracker noise on the poses and reports what survives,
  which is 0.24 mm from three poses at 0.2 mm and 0.55 mm from twenty-four at 1 mm - so a real
  calibration's floor is its measurement, and the noise-free tables above are the arithmetic under it.
- **Joint resolution is not modelled anywhere else.** The solver, the path check and the demo all
  assume each joint lands exactly on the value commanded. `armlab encoder` prices what the encoder
  count size costs instead: 0.22 mm median, 0.68 mm worst at 4096 counts per revolution, and
  `--path` puts the same number on a whole path (0.23 mm median, 0.48 mm worst on the circle). The loop is the place it was not priced, and it is now: a drive has no true velocity, it
  differentiates what its encoder measures, so resolution lands in the damping term before it lands
  in the error - at 4096 counts the tool error is unchanged (34.54 mm against 34.50) and the loop
  asks for 66% more torque, and it takes 1024 counts to move the error, where the drive saturates
  and the error is 13% worse. The encoder model is rounding to a count, with no interpolation in the
  default tables; the filter a drive puts on the measured velocity is priced in its own section below,
  and so is the interpolation that buys the same torque back another way. The compliance between the
  joint and the sensor is priced in the section below
  (`bench.joint_compliance_case`): the torque the dynamics already computes deflects the joint by
  `tau / K`, and at 1000 N m/rad that is 3.76 mm of tool error on the standard move, more than the
  encoder's 0.22 mm and far more than the calibration's 2 um, and unlike either it is proportional to
  the torque, so it is largest where the arm works hardest and no calibration measured at low torque
  removes it. The same section reports the joint's own locked resonance, which at these stiffnesses
  sits inside the loop's bandwidth. A stiffness that varies with the load is
  priced in the section above (`softened_deflection_rad`): two slopes with a knee, worth 50% more
  deflection at twice the knee torque and 225% at four times on the softest ratio. The angle half is priced in the same section (`stiffness_ripple_rows`): a harmonic drive's
  stiffness also varies around a revolution, two cycles per turn, and at 30 N m a 20% ripple swings
  the joint's deflection from 25.0 to 37.5 mrad - 1.57 mm of tool error at the compliance section's
  scale, coming and going with the pose at a fixed load, which is neither an offset nor a scale and
  so survives every calibration. The motor side of the inertia is in now (`two_inertia_rows`,
  the section above): the rotor reflects through the reduction as `N^2 J_rotor`, sits on the far side
  of the joint's spring, and adds a mode at `sqrt(K (1/Jm + 1/Jl))` above the joint's own
  antiresonance rather than moving it - 1591.6 Hz against 11.4 at 1:1, 15.2 against 11.4 at 50:1.
  Putting the rotor on the link's own node instead, which is the obvious shortcut, gives 7.5 Hz at
  50:1 and is wrong in sign. A flexible link is priced now (`link_bending_rows`, the section below): the links as aluminium
  tubes on the capsule radii give 361 Hz for the upper arm against the joint's 11.4, and
  0.0036 mm of droop at the tool against the compliance's 3.76, so the joint is the spring and
  the omission is bounded - the link's own bending is not in the arm's mode
  assembly either, the coupling is (the section below computes
  the arm's own modes as a flexible-joint chain, and they are not the per-joint numbers: 30.72 Hz on
  its own is 71.80 Hz in the arm). The belt is in now (`belt_stiffness_nm_per_rad`, `belt_rows`, the section below), as a sweep rather than a value because no belt is specified here: EA from 20 to 500 kN on 15 to 40 mm pulleys is 18 to 3200 N m/rad, which is 24% to 98% of the compliance against the joint's assumed 1000 - so on any real belt the joint's spring is the second spring, and the 50:1 mode is 2.0 to 13.3 Hz rather than 15.2. Its span mode is in now (`belt_span_hz`, `belt_span_rows`, the section below): a span is a string, and from a slack 30 N to the 480 N the joint's rated torque gives through a 25 mm pulley its mode runs 49 to 392 Hz, which is 4 to 34 times the joint's 11.4 Hz - so a tensioned belt is a spring and the section above is the whole story, while a slack one is where the string mode gets within a factor of four. The tension is supplied rather than set by an installation, and a belt's own damping is not here.
- **The numeric solver is mine.** Its 56% is a statement about this implementation with a zero seed,
  not about damped least squares in general. That is why the restarts column is there. Its per-solve
  time is wall clock, so it is printed by `armlab bench` and not committed: only the ratio against the
  closed form is, because that is the number the answer depends on and the only one a re-run
  reproduces.

### How wrong the assumed masses would have to be to matter

The Limits say the masses and the inertias are assumed and nothing was measured. That is a limit only
if the answer depends on them, so scale every mass together - each link's inertia is computed from its
mass, so one factor moves both - and re-time the move the timing tables use:

```bash
python3 -c "from armlab import bench; print(bench.mass_sensitivity_markdown(bench.mass_sensitivity()))"
```
```
| mass scale | move time | peak torque usage | worst joint |
| ---: | ---: | ---: | ---: |
| 0.5x | 0.467 s | 0.23 | 2 |
| 0.7x | 0.467 s | 0.32 | 2 |
| 1.0x | 0.467 s | 0.46 | 2 |
| 1.4x | 0.467 s | 0.64 | 2 |
| 2.0x | 0.467 s | 0.92 | 2 |
| 3.0x | does not fit | 1.13 | 2 |
```

The move fits its torques at the speed-limited time at every scale up to 2x, so its time does not move
at all: 0.467 s throughout, and the peak usage rises almost exactly in proportion, 0.46 at the assumed
masses and 0.92 at twice them. The timing only changes once the masses are 2.4 times what this package
assumes, which is where the elbow reaches its torque limit.

So for this move the mass assumption is worth nothing - the answer is set by the speed and acceleration
limits, not by the masses - and the assumption only becomes load-bearing for a machine half again
heavier and a faster move. That is the honest scope of the Limits entry: it matters, but not for the
table above it.

### Whether the pattern of joint zeros is the best case or the worst

The Limits say every calibration table in this README gives all six joints the same offset magnitude
with random signs, "so those tables are the best case for a calibration, not a worst one". That is a
claim about a pattern, and it can be measured: `calibrate_offsets(independent=True)` draws each
joint's offset from `U(-a, a)` instead, which is what six joints with six different mistakes look like,
and the sweep averages the answer over six seeds.

```bash
python3 -c "from armlab import bench; print(bench.calibrate_patterns_markdown(bench.calibrate_patterns(noise_mm=0.2, noise_deg=0.05)))"
```
```
| zero pattern | poses | tracker noise | before | after | worst of the seeds |
| --- | ---: | ---: | ---: | ---: | ---: |
| equal magnitude | 3 | - | 0.736 mm | 0.002 mm | 0.005 mm |
| equal magnitude | 24 | - | 0.736 mm | 0.000 mm | 0.001 mm |
| equal magnitude | 3 | 0.2 mm | 0.736 mm | 0.284 mm | 0.703 mm |
| equal magnitude | 24 | 0.2 mm | 0.736 mm | 0.111 mm | 0.240 mm |
| independent | 3 | - | 0.634 mm | 0.001 mm | 0.004 mm |
| independent | 24 | - | 0.634 mm | 0.000 mm | 0.000 mm |
| independent | 3 | 0.2 mm | 0.634 mm | 0.284 mm | 0.703 mm |
| independent | 24 | 0.2 mm | 0.634 mm | 0.111 mm | 0.240 mm |
```

The pattern is invisible in the answer. Before calibration the equal-magnitude arm is the *worse* of
the two, 0.736 mm against 0.634, because giving every joint the full magnitude makes the longest
possible offset vector - so if either pattern is a worst case it is the one every table here uses.
After calibration both are at the rounding floor in the arithmetic, 0.002 mm and 0.001, because six
unknowns and three poses is an over-determined linear system that inverts whatever offsets it was
handed; and with a tracker's 0.2 mm on the poses both read 0.284 mm from three poses and 0.111 mm from
twenty-four, to the printed digit.

So the sentence in the Limits was the wrong caveat. The calibration tables are not a best case for the
offset pattern - the pattern does not matter - and what limits them is the measurement, which is what
the noise column of the calibration section already said. The Limits entry now says that instead.

### What a cable in the arm costs, and why it is not the coupling

The Limits say the six joint boxes are not independent, that `collide --box-usage` measures the part
self-collision takes, and that cable routing is still absent and would take more of the range. So put
the simplest cable in: anchored at the base, run to the wrist housing, with one service loop at each
joint it crosses. A loop of radius `r` at a joint that turns by `q` eats `r |q|` of cable, so the run
costs `L0 + sum_i r_i |q_i|` and the arm can only be where the cable reaches.

```bash
python3 -m armlab cable
```

<!-- cable:start -->
| cable slack | j0 | j1 | j2 | j3 | j4 | j5 | mean |
| ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 5% | 12% | 12% | 12% | 17% | 37% | 27% | 20% |
| 10% | 22% | 27% | 27% | 37% | 71% | 56% | 40% |
| 20% | 41% | 56% | 56% | 71% | 100% | 100% | 71% |
| 50% | 100% | 100% | 100% | 100% | 100% | 100% | 100% |

One service loop per joint, so the cable costs sum_i r_i |q_i| and the constraint is a
scaled box: at 5% of slack the tightest joint keeps 12% of its range and the mean is 20%.
Every joint loses in proportion to its own loop radius, and none of them loses because of
where another joint is - which is the shape of coupling the box-usage table attributes to
self-collision. A looped cable is a scaled box, so the cable the Limits blame for coupling
cannot be the coupling they measure.
<!-- cable:end -->

Every joint loses in proportion to its own loop radius and its own range, and no joint loses because
of where another one is. That is a scaled box, and it is the shape of constraint the cable sentence in
the Limits implies - which is the finding: a looped cable cannot produce the coupling the box-usage
table measures, where the shoulder keeps 79% and the elbow 82% because the arm folds into itself. The
coupling there is the arm's geometry. A cable that shared its length between joints - a bundle routed
without service loops, where slack given to one joint is taken from another - would couple them, and
that needs the harness drawing this repository does not have. What this section buys is the negative:
the cable is not the reason the boxes are not independent.

### What a smoother profile costs the same move

The timing above steps the acceleration straight to its limit, which no real drive does: it ramps the
acceleration, and the ramp is jerk. `smooth` times the same move both ways at four jerk limits:

```bash
python3 -m armlab smooth 0 0 0 0 0 0   0.6 -0.5 0.7 0.4 -0.3 0.5
```

```
The same joint-space move, timed as a trapezoid and as jerk-limited S-curves. Speed and
acceleration limits are the package defaults; the jerk limit is per joint, in rad/s3.

| jerk limit (rad/s3) | move time | against the trapezoid | peak path speed |
| --- | --- | --- | --- |
| 40 | 1.171 s | +150.9% | 1.708 |
| 80 | 0.762 s | +63.4% | 2.623 |
| 160 | 0.592 s | +26.8% | 3.333 |
| 320 | 0.529 s | +13.4% | 3.333 |

The same joint move, timed twice: once as a trapezoid (acceleration steps straight to its
limit) and once as a symmetric S-curve that ramps the acceleration at the jerk limit. The
trapezoid takes 0.467 s. At 40 rad/s3 of jerk the move takes 1.171 s (+150.9%) and at 320 it
takes 0.529 s (+13.4%). The cost does not go to zero as the jerk limit rises - it converges
on the trapezoid from above, because the acceleration ramp still has to be paid for - and at
the tight end the profile is slow enough to be triangular, so the speed limit is never
reached: 1.708 against a limit of 3.333.
```

Nothing above moved: every other timing number in this README is still the trapezoid, because the
jerk limit is a drive setting this package has no data for. What the table says is how much of those
numbers is a floor rather than an estimate - a servo with a tight jerk limit on a short move can take
twice the time, and the torque section's flat-limit caveat is the same kind of caveat from the other
side.

### What a real motor curve costs the same move

The torque limits above are flat: every joint can deliver its limit at any speed. A motor cannot. Its
torque falls roughly in a straight line from stall at zero speed to nothing at the no-load speed,
because the back-EMF takes the voltage the current needs. `--motor-curve` puts that curve in, with
stall torque equal to the joint limit and no-load speed equal to the speed limit, which is the most
favourable curve those two numbers allow.

```bash
python3 -m armlab timing 0 0 0 0 0 0   0.6 -0.5 0.7 0.4 -0.3 0.5 --torque --payload 1.2 --motor-curve
```

On a flat limit that 1.2 kg move fits at 1.66 times the speed-limited time: 0.772 s. On the curve it
needs 10.13 times, 4.729 s, because the joints are near their speed limits exactly where the torque
has fallen furthest. Six times the time is the price of the flat-limit assumption, and it is why
"the torque limit is respected" is not the same claim as "the move can be made".

`dyn --move ... --motor-curve` asks the same question of one move instead of a time scale: the same
move, timed at the speed limit, has its worst point at joint 1 running 2.00 rad/s, where it asks for
114 times the torque the motor still has there, against 114% of the flat limit. The joint that runs
out first is not even the same one: on a flat limit it is joint 2.

### What friction costs the same move

Every torque above is what the move needs from the motors, as if the joints were frictionless. They
are not: a joint spends torque on its own bearings and seals before any of it reaches the link, and
that torque is not free, it is current the drive has to supply. `--friction` adds it back as a
fraction of each joint's own torque limit, so the size of the assumption is a number you can argue
with instead of a made-up newton-metre, and `--friction-viscous` adds the part that grows with speed.

```bash
python3 -m armlab timing 0 0 0 0 0 0   0.6 -0.5 0.7 0.4 -0.3 0.5 --torque --payload 1.2 \
        --friction 0.02 --friction-viscous 0.01
```

```
torque      at this pace the move needs 114% of joint 2's limit.
            it fits at 1.66 times the time: 0.772 s, with joint 2 at its limit.
            with friction worth 2% of each limit (and 1.00% per rad/s) the same move needs 2.04 times the time: 0.952 s, against 1.66 and 0.772 s without it. The joint spends that torque, so it is added to what the motor has to deliver.
```

Friction that costs a fifth of what the move already asks for costs about a fifth more time, and the
cost is not linear in the assumption:

| friction, fraction of each limit | same move needs | against no friction |
| --- | --- | --- |
| none | 1.66x the time, 0.772 s | - |
| 2% Coulomb | 1.92x, 0.894 s | +16% |
| 2% Coulomb, 1% per rad/s viscous | 2.04x, 0.952 s | +23% |
| 5% Coulomb | 2.81x, 1.311 s | +69% |

`dyn --move ... --friction 0.02 --friction-viscous 0.01` asks the same question of one move: the
worst joint goes from 114% of its limit to 118%, still joint 2. With `--motor-curve` on top the
curve dominates - the worst point is already 134 times what the motor has there - and 2% of friction
moves that number by less than one percent, which is worth knowing before spending an afternoon
measuring friction on a joint whose problem is speed.

Both friction terms are assumptions, like the masses and the limits, and they default to zero so
every number elsewhere in this README is unchanged.

### What a gearbox costs the same move

Every number above is an arm with no gearbox, which is not how an arm is built: a servo's rotor turns
through a reduction, and two things come back through it. The rotor is felt at the joint as the ratio
squared times its own inertia - it turns with the joint whatever the arm is doing, so it lands on the
mass matrix diagonal and nowhere else - and the mesh loses a fraction of the torque, so the motor
delivers the joint torque divided by the efficiency. `gearbox` prices both on the same move the rest of
this section uses, with a 0.0001 kg m^2 rotor and an 85% mesh, both assumed:

```bash
python3 -m armlab gearbox --write results/gearbox.json
```

```
The same move with a gearbox: 0.0001 kg m^2 of rotor behind each joint, mesh efficiency 85%.

| gear ratio | rotor felt at each joint | against joint 1's own inertia | time, inertia only | time, inertia and mesh |
| --- | --- | --- | --- | --- |
| 10:1 | 0.0100 kg m^2 | 0.02x | 1.68x, 0.786 s | no fit: 109% of joint 2 at 12x the time |
| 50:1 | 0.2500 kg m^2 | 0.46x | 2.33x, 1.087 s | no fit: 109% of joint 2 at 12x the time |
| 100:1 | 1.0000 kg m^2 | 1.84x | 3.71x, 1.732 s | no fit: 110% of joint 2 at 12x the time |

Without a gearbox the same move needs 1.66 times the speed-limited time (0.772 s). The rotor
is felt at every joint as the ratio squared times its own inertia, so at 50:1 it is 0.46
times what the arm itself has at joint 1 - half the whole arm, in one number - and the move
goes to 2.33 times the time (1.087 s). The wrist is worse: this arm's wrist bodies are lumps
of a few grams, so the same rotor is 1202 times the inertia joint 6 has to move, which is
the honest reason a real wrist is geared and this model's is not.

The mesh is the part slowing down cannot pay for. With 85% efficiency the motor delivers the
joint torque divided by it, and at the slowest pace this sweeps (12 times the time) the pose
itself still needs 93% of joint 2's limit, so the 18% the mesh adds takes it to 110% and no
further slowing helps: the pose has to be held whatever the speed. That is the same gravity
floor the friction section runs into from the other side.
```

The two costs behave differently under the one lever a move has. Slowing it divides the inertial
torque by the square of the slow-down factor, so the rotor's inertia is a cost at speed and only at
speed: at 50:1 it is what turns a 1.66 into a 2.33, and a slower move buys it back. The mesh does not
move at all, because it multiplies every torque the motor delivers, including the gravity torque that
is there while the arm stands still - a pose that needs 93% of joint 2's limit needs 93% of it at any
pace, so the 18% the mesh adds has nowhere to come from. That is also why the wrist number above is
worth reading twice: this arm's wrist bodies are lumps of a few grams, and no real wrist is that close
to being inertia-free.

Both are assumptions, like the masses and the limits: the rotor and the mesh are numbers this
repository made up, and both default to off, so every other number in this README is still the
gearless arm it was.

### What the winding says about repeating the move

Every torque number above is checked against a flat joint limit, and a flat limit reads as if it were
there forever. A winding is not a torque source: copper loss heats it and the heat leaves through a
thermal resistance, so what a drive can do continuously is set by the temperature it settles at, not
by the torque it can reach for a second. `thermal` adds that limit, with both of its constants
assumed and named: the joint limit is read as the continuous rating, so holding it forever is what
reaches 100 K of rise, and the winding's time constant is 60 s. Copper loss goes as torque squared,
so the model is `d(theta)/dt = (u^2 * 100 K - theta) / 60 s` with `u` the torque over the joint's own
limit.

```bash
python3 -m armlab thermal --move 0 0 0 0 0 0 0.6 -0.5 0.7 0.4 -0.3 0.5
```

```
The move 0 0 0 0 0 0 0.6 -0.5 0.7 0.4 -0.3 0.5, 0.467 s of motion, repeated until its winding
settles. Peak is the largest torque anywhere in the move as a fraction of its joint's limit; RMS is
what the temperature settles from, and the duty cycle allowed is 1 over the RMS fraction squared.
The last column is the rise the move would settle at if it were run back to back, which is the case
the duty column exists to rule out.

| payload | peak | RMS | flat limit | duty allowed | continuous settle |
| --- | --- | --- | --- | --- | --- |
| 0.0 kg | 46% | 38% | fits | continuous | 14 K |
| 0.5 kg | 74% | 61% | fits | continuous | 37 K |
| 1.0 kg | 103% | 84% | refused | continuous | 70 K |
| 1.5 kg | 131% | 107% | refused | 87% | 114 K |
| 2.0 kg | 159% | 130% | refused | 59% | 169 K |
| 3.0 kg | 216% | 176% | refused | 32% | 311 K |
```

The flat limit is the stricter test for this move, and that is the result worth keeping. Peak torque
is only about 1.2 times RMS over a trapezoidal move, so the two criteria sit a factor of 1.5 apart in
duty, and the payload a reader would refuse on the flat limit - 1.0 kg, peak 103% - is one this arm
can hold continuously, settling 70 K above ambient. Between 1.0 and 1.5 kg the thermal limit becomes
the binding one: at 1.5 kg the move may run 87% of the time, at 2 kg 59%, at 3 kg 32%.

What the table cannot say is anything about a real winding. Both constants are assumptions, and the
answer is proportional to them: a winding rated to 60 K instead of 100 K moves every duty cycle down
by the same factor, and a 30 s time constant shortens the time to reach any given rise without moving
the settled temperature at all, which is the whole reason the settled column exists. Holding a pose
between moves is charged nothing, so a task that dwells under load heats more than this says. The
torque itself comes from the same assumed masses and inertias as the rest of the package, and the
motor curve and friction terms are off unless they are asked for, so this is a thermal limit on an
idealised arm rather than on a real one.

### Whether the dwell between moves is the hot part

The thermal section above charges the move and nothing else, and its own prose said a task that dwells
under load heats more than it reports. That was a guess, and measuring it says the opposite. A dwell
is a segment of the cycle too: the arm stops, holds the payload against gravity, and draws whatever
torque that pose needs. `thermal --hold-table` puts that segment in and weights the mean square by
its duration:

```bash
python3 -m armlab thermal --hold-table --payload 3.0
```

```
The move 0 0 0 0 0 0 0.6 -0.5 0.7 0.4 -0.3 0.5 repeated with a dwell at the zero pose between
repetitions, 3.0 kg held. The move alone is 0.47 s; each row adds that much dwell to the cycle.

| dwell | cycle | held torque | RMS over the cycle | duty allowed | continuous settle |
| --- | --- | --- | --- | --- | --- |
| 0 s | 0.47 s | 175% | 176% | 32% | 311 K |
| 2 s | 2.47 s | 175% | 163% | 38% | 265 K |
| 5 s | 5.47 s | 175% | 161% | 39% | 259 K |
| 10 s | 10.47 s | 175% | 160% | 39% | 256 K |
```

The dwell cools. At 3 kg the move alone may run 32% of the time, and adding two seconds of holding
between repetitions takes it to 38% - because the held pose draws 175% of the limit while the move's
own RMS is 176%, and the move spends its time above its own average. The gain saturates by about two
seconds: a longer dwell buys 1 more point, because past that the cycle's mean square is simply the
held torque. The same shape holds at 1 kg, where the move alone is already continuous and the dwell
only lowers where it settles, 70 K to 58 K.

What the table cannot say is that holding is always cheap. It charges one pose, held still, with no
servo activity: a real hold has encoder noise and a drive fighting it, and a pose held further out
costs more - the held torque column is the number to check before believing a row. It also says
nothing about the dwell's other cost, which is time, and it holds the same assumed constants as the
section above: 100 K rated rise, a 60 s time constant, and a torque from the same assumed masses.

### Where to leave the arm standing

The dwell table charges one pose. The pose is not a detail: the same payload held with the arm
stretched costs the shoulder many times what it costs folded over the base, because gravity torque is
a lever arm. So "park it anywhere" is a decision about which joint stays hot while the cell waits, and
`thermal --park` samples the joint limits and scores each pose by the largest gravity torque it needs:

```bash
python3 -m armlab thermal --park --payload 3.0
```

```
Where to leave the arm standing, 3.0 kg held: 4000 poses sampled inside the joint limits, 3267
collision free, 1636 of those with at least 25% of the best manipulability in the sample, scored by
the largest gravity torque as a fraction of its joint's limit. A pose the arm cannot stand in, or
cannot start a move from, is not a park pose. 341 of the collision-free samples sit within 0.2 rad
of the wrist singularity, where the tool cannot move sideways at all, and 0 of them survive the
floor.

| pose | held torque | worst joint | manipulability | wrist from singular | tool axis | duty allowed there |
| --- | --- | --- | --- | --- | --- | --- |
| least heat | 52% | 5 | 0.0086 | 1.71 rad | down | continuous |
| zero pose | 175% | 2 | 0.0000 | 0.00 rad | up | 33% |
| most heat | 203% | 5 | 0.0183 | 1.57 rad | level | 24% |

Least heat at q = [2.30, 1.30, -2.47, 0.05, -1.71, 0.37],
most at q = [-0.36, -0.44, 0.46, 1.19, 1.57, 0.57].
```

At 3 kg the difference is still a factor of more than three: the zero pose holds the payload at 175%
of the shoulder's limit and could only run a third of the time, while the best of the sampled poses
holds it at 52% and is continuous. The zero pose is the arm straight out in front, which is the worst
place to leave a loaded arm and the default every `q = [0, 0, 0, 0, 0, 0]` in this README starts
from - and its manipulability is exactly zero, so it is a singularity as well as a bad park.

Two filters got the answer to that number, and each one showed the previous answer was about a pose
the arm could not use. The collision check came first: 733 of the 4000 sampled poses put the arm
through itself or through the floor, and the cheapest pose in the unfiltered sample was one of them,
so filtering cost the answer 5 points, 26% to 31%. Then the manipulability floor: of the 3267
collision-free poses, 1636 have at least a quarter of the best manipulability in the sample, and
restricting to those costs another 21 points, 31% to 52%. A pose the arm can hold but cannot start a
move from is not a park pose either.

What the table still cannot say is that the best pose is a pose a task can use: the four columns are
gravity torque, self-collision, manipulability, the wrist's distance from its singularity and the way
the tool points, and the travel section below adds what it costs to leave. What is left is a cell's
own layout - where the part is, what the tool has to reach - and the quarter-of-the-best floor, which
is a choice this repository made rather than a standard. It is also one sample of 4000 from a uniform
draw inside the limits: the true minimum is lower than the number printed, and a different seed finds
a different pose with about the same score.


The last column is the wrist's own singularity, where axes 4 and 6 line up and the tool cannot move
sideways at all: the pose is cheap to hold and useless to start a move from. 341 of the 3267
collision-free samples sit within 0.2 rad of it - the zero pose is exactly on it, at 0.00 rad - and
none of them survive the manipulability floor, which is the useful thing the column says: the floor
is doing this job already, so a separate rule for the wrist would be a second filter with nothing
left to remove. The best pose sits 1.71 rad from the singularity, and the most expensive one 1.57.

The tool axis column is the last thing the table's caveat used to list: which way the flange's own z
axis points. It is the one column here that is a property of the cell rather than of the arm - a park
that leaves the tool pointing down is one a tool changer, a camera or a covered holder can use, and
one pointing up is a pose the arm is only resting in. The cheapest pose points the tool down, the
zero pose points it straight up, and the most expensive one is level, so on this arm the cheap park
is also the usable one. That is a coincidence of this geometry, not a rule: nothing in the search
scores the direction, and a cell that needs the tool pointing a particular way should filter on the
column rather than assume it.


### What it costs to leave the pose

The table scores holding a pose and says nothing about leaving it, which is the last thing its own
caveat lists: the best park could be folded under the base, two radians from every task the cell
has. `--task X Y Z` closes that by solving a task pose - the tool pointing down at that point - and
adding up the joint travel from the cheapest park and from the zero pose:

```bash
python3 -m armlab thermal --park --payload 3.0 --task 0.35 0.10 0.15
```

```
Where to leave the arm standing, 3.0 kg held: 4000 poses sampled inside the joint limits, 3267
collision free, 1636 of those with at least 25% of the best manipulability in the sample, scored by
the largest gravity torque as a fraction of its joint's limit. A pose the arm cannot stand in, or
cannot start a move from, is not a park pose. 341 of the collision-free samples sit within 0.2 rad
of the wrist singularity, where the tool cannot move sideways at all, and 0 of them survive the
floor.

| pose | held torque | worst joint | manipulability | wrist from singular | tool axis | duty allowed there |
| --- | --- | --- | --- | --- | --- | --- |
| least heat | 52% | 5 | 0.0086 | 1.71 rad | down | continuous |
| zero pose | 175% | 2 | 0.0000 | 0.00 rad | up | 33% |
| most heat | 203% | 5 | 0.0183 | 1.57 rad | level | 24% |

Least heat at q = [2.30, 1.30, -2.47, 0.05, -1.71, 0.37],
most at q = [-0.36, -0.44, 0.46, 1.19, 1.57, 0.57].

Getting from the park pose to a task pose at (0.35 0.10 0.15) with the tool pointing down takes 7.02
rad of joint travel from the cheapest park and 7.20 rad from the zero pose. So the heat-optimal park
costs 0.18 rad less travel than the pose the table calls a bad park - which is the answer to the
question the table cannot ask, and it is small: what dominates the travel is the task pose's own
wrist roll, not the pose the arm waits in.
```

The answer is that the cheap park is not expensive to leave: 7.02 rad against the zero pose's 7.20,
so the heat-optimal pose costs 0.18 rad less travel as well as a fifth of the heat. Most of that 7
rad is the task pose's own wrist roll, which is a property of the pick and not of the park, so the
number to read is the difference, not the total.

`--task` takes more than one point, which is the case a cell actually has, and the answer changes
with it: over two picks on either side of the base the travel averages 7.10 rad from the cheapest
park and 6.90 from the zero pose, so the cheap park costs 0.20 rad more on average rather than
0.18 less. One pick is one pick; the number that matters is the set.

```bash
python3 -m armlab thermal --park --payload 3.0 --task 0.35 0.10 0.15 --task 0.30 -0.15 0.25
```

```
Where to leave the arm standing, 3.0 kg held: 4000 poses sampled inside the joint limits, 3267
collision free, 1636 of those with at least 25% of the best manipulability in the sample, scored by
the largest gravity torque as a fraction of its joint's limit. A pose the arm cannot stand in, or
cannot start a move from, is not a park pose. 341 of the collision-free samples sit within 0.2 rad
of the wrist singularity, where the tool cannot move sideways at all, and 0 of them survive the
floor.

| pose | held torque | worst joint | manipulability | wrist from singular | tool axis | duty allowed there |
| --- | --- | --- | --- | --- | --- | --- |
| least heat | 52% | 5 | 0.0086 | 1.71 rad | down | continuous |
| zero pose | 175% | 2 | 0.0000 | 0.00 rad | up | 33% |
| most heat | 203% | 5 | 0.0183 | 1.57 rad | level | 24% |

Least heat at q = [2.30, 1.30, -2.47, 0.05, -1.71, 0.37],
most at q = [-0.36, -0.44, 0.46, 1.19, 1.57, 0.57].

| task pose | travel from the cheapest park | from the zero pose |
| --- | --- | --- |
| (0.35 0.10 0.15) | 7.02 rad | 7.20 rad |
| (0.30 -0.15 0.25) | 7.17 rad | 6.60 rad |

2 of the 2 task poses are reachable. Where they are, the travel averages 7.10 rad from the cheapest
park and 6.90 rad from the zero pose, and the worst is 7.17 rad. Across this set the park pose costs
0.20 rad, which is the number a cell with more than one pick needs - and it is not the single-pose
answer, where the same pose came out cheaper to leave.
```

What this cannot say: the task set is whatever the caller passes, and a cell that reaches to both
sides of the base is not the same as one that reaches up; the tool is assumed to point straight down,
which is the usual pick and a choice this makes; and the travel is reported both ways in the section above
(`park_travel_time`): in radians, where the heat-optimal park is 0.18 rad shorter to leave, and in
seconds, where it is 0.12 s slower on one pick and 0.49 s slower on the other, because the joint that
binds the move is not the joint that carries the angle sum.
### The same trip in seconds, which reverses the answer

The park section said its travel is the sum of the joint angles moved and not the time it takes, so a
joint moving 3 rad slowly costs more than the sum says. `timing.move` already paces a path by the
tightest joint, so the trip has a duration and a joint that binds it - and the two parks do not rank
the same way in seconds as they do in radians.

```bash
python3 -c "from armlab import thermal; r = thermal.park_search(payload_kg=3.0, n=4000, seed=0); tasks = [(0.35, 0.10, 0.15), (0.30, -0.15, 0.25)]; rows = [{'task_xyz': list(t), 'cheapest': thermal.park_travel_time(r['best']['pose'], t), 'zero': thermal.park_travel_time([0.0] * 6, t)} for t in tasks]; print(thermal.park_time_markdown(rows))"
```
```
| task pose | from the cheapest park | from the zero pose |
| --- | --- | --- |
| (0.35 0.10 0.15) | 7.02 rad, 1.24 s (joint 5) | 7.20 rad, 1.12 s (joint 5) |
| (0.30 -0.15 0.25) | 7.17 rad, 1.55 s (joint 0) | 6.60 rad, 1.06 s (joint 5) |
```

On the first pick the heat-optimal park is the shorter trip in radians and the *slower* one in
seconds: 7.02 rad against 7.20, and 1.24 s against 1.12. That is the radian sum ranking the two parks
the wrong way round. On the second pick it is slower both ways, 7.17 rad and 1.55 s against 6.60 and
1.06, and the reason is in the binding joint: that move is set by the base, joint 0, which is slow,
while the zero pose's is set by the wrist roll that dominates the radian sum. A pose that moves the
base less is a pose that gets there sooner, and the sum of angles cannot see that.

So the sentence the section used to end on is right and its conclusion was not: the radians are a
proxy for the time, and on this cell the proxy ranks the two parks the wrong way round. The park
table's own question - which pose is cheapest to hold - is unaffected, because holding is heat; what
changes is the answer to leaving it.

### What the joints' own friction carries

The rows above are the motor's torque alone, which is what the winding's heat follows. A joint also
has friction, and in a park that matters in a way it does not matter in a move: the arm is not going
anywhere, so every joint's friction is fully engaged and carries its share of the gravity torque
before the motor has to. `--friction` takes it as a fraction of each joint's limit - the same
convention `dyn --friction` uses - and the table prints the motor's share beside it:

```bash
python3 -m armlab thermal --park --payload 3.0 --friction 0.12
```

```
Where to leave the arm standing, 3.0 kg held: 4000 poses sampled inside the joint limits, 3267
collision free, 1636 of those with at least 25% of the best manipulability in the sample, scored by
the largest gravity torque as a fraction of its joint's limit. A pose the arm cannot stand in, or
cannot start a move from, is not a park pose. 341 of the collision-free samples sit within 0.2 rad
of the wrist singularity, where the tool cannot move sideways at all, and 0 of them survive the
floor. Joint friction worth 12% of each limit carries its share of that torque first, which is the
second number in each row.

| pose | held torque, with friction | without | worst joint | manipulability | wrist from singular | tool axis | duty allowed there |
| --- | --- | --- | --- | --- | --- | --- | --- |
| least heat | 40% | 52% | 5 | 0.0086 | 1.71 rad | down | continuous |
| zero pose | 163% | 175% | 2 | 0.0000 | 0.00 rad | up | 38% |
| most heat | 191% | 203% | 5 | 0.0183 | 1.57 rad | level | 27% |

Least heat at q = [2.30, 1.30, -2.47, 0.05, -1.71, 0.37],
most at q = [-0.36, -0.44, 0.46, 1.19, 1.57, 0.57].
```

Twelve percent of each limit is worth twelve points of the shoulder's limit on every pose, because it
is the same fraction everywhere: the ranking does not change, and the best pose is still the one the
frictionless search found. What changes is what the numbers mean. The zero pose's duty goes from 33%
to 38% and the best pose was already continuous, so friction is not what makes a bad park acceptable -
it is a tenth of the shoulder's limit against the 175% the zero pose asks for. The ratio between the
two does improve, from 3.4 to 4.1, which is the honest size of the effect.

Two things this cannot say. The friction is uniform, so it cannot show a real arm, where the
shoulder's friction is much larger in absolute terms than the wrist's and the fraction of each limit
is not the same; and it is a static credit only: the moment the arm moves, friction turns from
something that holds the load into something the motor has to overcome, which is why `dyn --friction`
charges for it rather than crediting it. A park that leans on friction is a park the arm is resting
in, not one it is holding.

### Following it with a loop

Every timing number above is a plan. A plan is what the joints are asked for; what they do is the
business of a controller, and the difference is the thing a cell notices. `track` closes two loops on
the same move - PD with the gravity term fed forward, and computed torque, which cancels the inertia
and the velocity term as well - at the same inertia-scaled gains, and reports the error at the tool
rather than in joint space:

```bash
python3 -m armlab track
```

```
| bandwidth | law | peak tool error | rms tool error | peak torque |
| --- | --- | --- | --- | --- |
| 10 Hz | PD + gravity | 139.60 mm | 102.18 mm | 100% |
| 10 Hz | computed torque | 0.08 mm | 0.06 mm | 100% |
| 40 Hz | PD + gravity | 111.31 mm | 80.00 mm | 100% |
| 40 Hz | computed torque | 0.02 mm | 0.02 mm | 100% |

The move is the one above, run at 1.66 times the speed-limited time, which is the pace the
torque check says fits. PD plus the gravity term leaves 140 mm of tool error at 10 Hz and
111 mm at 40 Hz: gravity is not the torque the move needs, it is the torque that keeps the
arm up, and a law that only compensates that has nothing to say about accelerating the
links. Computed torque, which cancels the inertia and the velocity term as well, tracks the
same plan to 0.08 mm and 0.02 mm.

The computed-torque column is a floor, not an accuracy claim: the plant it is driving is the
same model it inverts, so the only thing left is the loop's own discretisation. There is no
friction in this model, no gearbox, no unmodelled flexibility and no sensor noise, and every
one of those would land in that column first.
```

The move is run at the pace the torque check says fits, because at the speed-limited pace nothing can
follow it. Gravity feedforward is not enough by an order of magnitude: the torque a move needs is
mostly the torque that accelerates the links, and a law that only holds the arm up has nothing to say
about that. Raising the gain from 10 Hz to 40 Hz helps - 140 mm to 111 mm - and does not close the
gap, which is the classic reason gravity compensation is the first thing added to a robot controller
and never the last.

The peak torque column is 100% for both laws and that is the plan rather than the controller: the
move is run at the pace where joint 2 sits exactly on its limit, which is what "fits" means here, so
both loops spend the whole move against it. A loop cannot do better than a plan that is already at
the limit, which is the other reason the computed-torque number is a floor.

### What the encoder does inside the loop

The Limits price joint resolution in the solver, the path check and the demo, and say it is not
modelled anywhere else. The controller is that elsewhere, and it is a different kind of cost: a drive
with an encoder has no true velocity, it differentiates the position it measures, so the count size
lands in the damping term as well as in the error. The same move, PD with gravity, at 2 Hz where the
loop is not against its torque limit:

```bash
python3 -c "from armlab import bench; print(bench.encoder_tracking_markdown(bench.encoder_tracking()))"
```
```
| encoder | peak tool error | rms tool error | peak torque usage | against the exact loop |
| ---: | ---: | ---: | ---: | ---: |
| exact | 34.50 mm | 24.66 mm | 47% | 1.00x error, 1.00x torque |
| 16384 counts | 34.50 mm | 24.66 mm | 52% | 1.00x error, 1.12x torque |
| 4096 counts | 34.54 mm | 24.67 mm | 78% | 1.00x error, 1.66x torque |
| 1024 counts | 39.11 mm | 28.66 mm | 100% | 1.13x error, 2.13x torque |
```

The error barely moves and the torque does not. A 12-bit encoder, 4096 counts, leaves the tool error
at 34.54 mm against 34.50 mm with exact feedback, and asks for 66% more torque to do it, because every
count is a step and the damping term is the derivative of a staircase. Coarsen it to 1024 counts and
the loop spends the whole move against its torque limit, and only then does the error move: 39.11 mm,
13% worse. Resolution is a torque budget before it is an accuracy budget.

That is also why this table runs at 2 Hz and not at the bandwidth above. On the loaded move at 10 Hz
the exact loop already sits at 100% of its torque limit, so every row of an encoder sweep there reads
100% and the resolution hides behind the saturation - the number would be about the plan, not about
the encoder.


### When the arm is carrying something the model does not know about

The Limits' sentence is that the controller closes a loop but only against this same model: the plant
in every tracking table above is the equations the gains were computed from, so the loop is being
asked to follow a plan on the arm that wrote it. That is the smallest step off it, and it is one a
cell takes every time a tool is picked up after the gains were set, a cable's mass is left out of the
CAD, or the part is not the one that was modelled: the plant carries a payload, the controller
believes it carries none. The inertia, the Coriolis term and the gravity are all wrong by that mass,
in the direction a feedback loop cannot see until it has already moved.

```bash
python3 -c "from armlab import bench; print(bench.payload_mismatch_markdown(bench.payload_mismatch()))"
```
```
| payload on the plant | law | peak error, model matches | peak error, model blind | what not knowing costs | peak torque, blind |
| ---: | --- | ---: | ---: | ---: | ---: |
| 0.50 kg | pd gravity | 33.56 mm | 208.37 mm | +174.81 mm | 71% |
| 0.50 kg | computed torque | 0.87 mm | 84.94 mm | +84.08 mm | 75% |
| 1.00 kg | pd gravity | 33.65 mm | 346.10 mm | +312.45 mm | 100% |
| 1.00 kg | computed torque | 5.84 mm | 258.68 mm | +252.84 mm | 94% |
```

Each payload is run twice: once with the controller told, so its model matches the plant and the row
is the control, and once blind. The control column is what that loop does on that load when it knows
about it, which is not zero - at 2 Hz the PD loop is gain-limited at 33.56 mm whether or not it has
been told, and that is the encoder section's loop, run for the same reason it runs there: at 10 Hz
this plan is already against its torque limit and the mismatch would hide behind the saturation.

What not knowing costs is the difference. Half a kilo the model never heard about moves the tool
175 mm further from the plan under PD with gravity feedforward and 84 mm under computed torque: the
wrong gravity term is a standing torque error, the loop answers it with a standing position error,
and it does not go away with time because nothing in the loop knows the mass is there. Doubling it to
a kilo doubles the price, 312 mm and 253 mm, and at that load the blind loops are at 94% and 100% of
their torque limits, so the last row is partly saturation and partly droop.

The torque column is the part worth reading twice. It goes *down*, 75% to 71%, when the model is
wrong at half a kilo, because an arm that is drooping never reaches the pose the plan assumes and the
torque needed there is lower. A position error that costs nothing in torque is invisible to a torque
check, which is why a move can fit its limits and still not be followed.

Two things this does not change. The masses are still assumed, and the mass-sensitivity table above
still holds: the plan is insensitive to them up to 2.4x, and the loop is not - a factor the timing
never notices is a quarter of a metre at the tool. And computed torque is still worth having when it
is wrong: blind at half a kilo it is 2.5 times better than PD with gravity, 85 mm against 208 mm. The
0.87 mm in the control column is the floor, not the accuracy, and the table says how far the floor
falls when the model it inverts is off by a mass a hand can pick up.

## Interpolation: the other fix, and it is a different one

The filter is a fix to the differentiator. Interpolation is a fix to the thing being differentiated: a
drive that interpolates resolves the joint to `counts * factor` positions, four from the same
quadrature channels and sixteen or more by reading the analog signals. The rounding is still
rounding, at a finer step, and nothing else changes.

```bash
python3 -c "from armlab import bench; print(bench.encoder_interpolation_markdown(bench.encoder_interpolation()))"
```
```
<!-- encoder-interpolation:start -->
| interpolation | counts | joint step | peak tool error | peak torque usage | torque against the exact loop |
| ---: | ---: | ---: | ---: | ---: | ---: |
| 1x | 4096 | 1.53e-03 rad | 34.54 mm | 0.78 | 1.66x |
| 4x | 16384 | 3.83e-04 rad | 34.50 mm | 0.52 | 1.12x |
| 16x | 65536 | 9.59e-05 rad | 34.50 mm | 0.48 | 1.03x |
<!-- encoder-interpolation:end -->
```

The torque ask goes away: 1.66x against the exact loop at 4096 counts, 1.12x at four times the
resolution and 1.03x at sixteen, and 16x interpolation is 65536 counts - the same number a
16384-line encoder gives with quadrature, which is an ordinary part. What does not move is the error,
34.54 mm to 34.50, because the peak error was never the resolution's to begin with.

So the two fixes are not the same fix, and the difference is worth knowing before choosing one:
interpolation buys the torque back and leaves the error alone, and the filter above buys the torque
back and then takes 16% off the error as well, at the cost of a lag that a drive has to be stable
with. Neither is in the default tables, which is why the section above says what it says about them.

## A joint that softens, which is the shape a harmonic drive has

The compliance section above gives the joint one stiffness. A real one does not: the flexspline's teeth
engage over a short arc at low torque and the stiffness falls once the load takes up the backlash-free
region, which is the shape a manufacturer's stiffness curve has. Two slopes are the smallest model of
that - linear to a knee, then softer - and the deflection stays continuous at the knee.

```bash
python3 -c "from armlab import bench; print(bench.softening_markdown(bench.softening_compliance_rows()))"
```
```
<!-- softening:start -->
| stiffness past the knee | torque | linear joint | softened joint | extra deflection |
| ---: | ---: | ---: | ---: | ---: |
| 100% | 10 N m | 10.0000 mrad | 10.0000 mrad | +0.0% |
| 100% | 20 N m | 20.0000 mrad | 20.0000 mrad | +0.0% |
| 100% | 40 N m | 40.0000 mrad | 40.0000 mrad | +0.0% |
| 100% | 80 N m | 80.0000 mrad | 80.0000 mrad | +0.0% |
| 50% | 10 N m | 10.0000 mrad | 10.0000 mrad | +0.0% |
| 50% | 20 N m | 20.0000 mrad | 20.0000 mrad | +0.0% |
| 50% | 40 N m | 40.0000 mrad | 60.0000 mrad | +50.0% |
| 50% | 80 N m | 80.0000 mrad | 140.0000 mrad | +75.0% |
| 25% | 10 N m | 10.0000 mrad | 10.0000 mrad | +0.0% |
| 25% | 20 N m | 20.0000 mrad | 20.0000 mrad | +0.0% |
| 25% | 40 N m | 40.0000 mrad | 100.0000 mrad | +150.0% |
| 25% | 80 N m | 80.0000 mrad | 260.0000 mrad | +225.0% |
<!-- softening:end -->
```

At 100% past the knee the row is the linear joint the rest of the file assumes, which is the control.
At 50% the deflection is 50% more at twice the knee torque and 75% more at four times it; at 25% it is
150% and 225%. So the one-stiffness model is not wrong by a constant: it is right up to the knee and
then increasingly optimistic, and the error is largest at the peak of the move, which is exactly where
the compliance section already says the error lives. The knee and the ratio are assumed, like the
stiffness itself - a real curve is a manufacturer's measurement, and this is the shape it has.

### The same stiffness varies with the angle, and that is the part a calibration cannot see

The Limits' other half of that sentence: the stiffness varies with the load, which the section above
prices, and with the angle. A harmonic drive's stiffness is not constant around a revolution either -
the wave generator's elliptical shape gives two stiffness cycles per turn - so
`k(theta) = k0 (1 + eps cos(2 theta))`. Hold the torque and turn the joint, and the deflection swings
between `tau / (k0 (1 + eps))` and `tau / (k0 (1 - eps))`.

```bash
python3 -c "from armlab import bench; print(bench.stiffness_ripple_markdown(bench.stiffness_ripple_rows()))"
```
```
<!-- ripple:start -->
| stiffness ripple | deflection at the nominal stiffness | smallest over a turn | largest | swing |
| ---: | ---: | ---: | ---: | ---: |
| 0% | 30.000 mrad | 30.000 mrad | 30.000 mrad | 0.0% of nominal |
| 5% | 30.000 mrad | 28.571 mrad | 31.579 mrad | 10.0% of nominal |
| 10% | 30.000 mrad | 27.273 mrad | 33.333 mrad | 20.2% of nominal |
| 20% | 30.000 mrad | 25.000 mrad | 37.500 mrad | 41.7% of nominal |
<!-- ripple:end -->
```

At 30 N m and 1000 N m per rad the nominal deflection is 30 mrad, and a 20% ripple takes it from 25.0
to 37.5 mrad - a 12.5 mrad swing, which at the compliance section's 3.76 mm is 1.57 mm of tool error
that comes and goes with the pose at a fixed load. The reason it matters is the shape: a calibration
measured at one pose can remove an offset and a scale, and this is neither. It is a function of where
the joint is, so it survives every calibration and shows up as a repeatable error that depends on the
move rather than on the arm.

`eps` is an assumption like the stiffness itself, and the sweep is the only honest way to put it in a
table: a real drive's ripple is a manufacturer's measurement.

## The derivative filter a drive actually uses, and what it is worth

The section above says resolution is a torque budget before it is an accuracy budget, and that the
reason is the damping term being the derivative of a staircase. That is a property of the
differentiator, not of the encoder, and the fix a drive uses is a filter on the measured velocity.
This is that filter: first order, time constant `tau`, applied to the measured velocity only - the
reference's own derivative is untouched.

```bash
python3 -c "from armlab import bench; print(bench.encoder_filter_markdown(bench.encoder_filter()))"
```
```
| derivative filter | peak tool error | rms tool error | peak torque usage | against the exact loop |
| ---: | ---: | ---: | ---: | ---: |
| none | 34.54 mm | 24.67 mm | 78% | 1.00x error, 1.66x torque |
| 1 ms | 33.92 mm | 24.34 mm | 64% | 0.98x error, 1.36x torque |
| 2 ms | 33.28 mm | 24.00 mm | 57% | 0.96x error, 1.22x torque |
| 5 ms | 31.65 mm | 23.13 mm | 54% | 0.92x error, 1.15x torque |
| 10 ms | 28.95 mm | 21.76 mm | 50% | 0.84x error, 1.07x torque |
```

So the torque finding survives its own fix and inverts it: unfiltered the 4096-count loop spends 78%
of its budget where the exact loop spends 47%, and a 10 ms filter brings it to 50% - the resolution
cost is gone, and it was never an accuracy cost.

The error column was not expected. A 10 ms filter takes the peak tool error to 28.95 mm, below the
34.50 mm the loop gets from exact feedback, and it does that at every pace this move was run at
(-16% at the nominal time scale, -17% at twice it, -15% at four times, -12% at eight). Two
explanations were tested and both are wrong. Less damping is worse, not better:

```bash
python3 -c "from armlab import bench; print(bench.encoder_damping_markdown(bench.encoder_damping_control()))"
```
```
| damping ratio | exact loop, peak error | unfiltered encoder, peak error |
| ---: | ---: | ---: |
| 1.0 | 34.50 mm | 34.54 mm |
| 0.8 | 40.64 mm | 40.65 mm |
| 0.6 | 53.51 mm | 53.58 mm |
| 0.4 | 76.63 mm | 76.67 mm |
```

And the loop's high-frequency chatter does not explain the size: the standard deviation of the error's
second difference is 0.0110 mm with exact feedback, 0.0170 mm unfiltered and 0.0094 mm filtered, so the
filter does remove chatter, but by a thousandth of a millimetre against a five-and-a-half millimetre
error change. What is left is that a lagged velocity estimate changes how the damping term acts
through the move, and this repository has not isolated it: the measurement stands and the mechanism is
open. The next thing to run is the same sweep with the reference's velocity also filtered, which
separates the loop's response from the reference's.

## The joint's own spring, which is the error no calibration takes out

The Limits say the encoder model has no compliance between the joint and the sensor. A harmonic drive
is a spring: the torque the dynamics already computes deflects the joint by `tau / K`, and the tool
moves by that deflection through the arm's own Jacobian. Nothing has to be simulated - the torque is
the one the timing tables already produce, and the deflection is one multiplication.

What makes it different from every other error in this README is that it is proportional to the
torque. It is not noise, so it does not average out; it is largest exactly where the arm is working
hardest, so it is not what a calibration measures either, because a calibration is done at the torque
it is done at. The stiffness is an assumption, so it is swept:

```bash
python3 -c "from armlab import bench; print(bench.joint_compliance_markdown(bench.joint_compliance_case()))"
```
| joint stiffness | worst tool error | worst joint | its deflection | peak torque | the joint's own resonance |
| ---: | ---: | ---: | ---: | ---: | ---: |
| 200 N m/rad | 18.81 mm | 2 | 1.577 deg | 5.5 N m | 5.1 Hz |
| 500 N m/rad | 7.53 mm | 2 | 0.631 deg | 5.5 N m | 8.1 Hz |
| 1000 N m/rad | 3.76 mm | 2 | 0.315 deg | 5.5 N m | 11.4 Hz |
| 2000 N m/rad | 1.88 mm | 2 | 0.158 deg | 5.5 N m | 16.1 Hz |
| 5000 N m/rad | 0.75 mm | 2 | 0.063 deg | 5.5 N m | 25.5 Hz |
| 10000 N m/rad | 0.38 mm | 2 | 0.032 deg | 5.5 N m | 36.0 Hz |

The error is exactly proportional to the compliance, which is what makes it a different kind
of number from everything else in this README: at 10000 N m/rad it is 0.38 mm and at 200 it
is 18.81 mm, and no amount of averaging takes it out because it is not noise. Compare the
encoder's 0.22 mm and the calibration's 2 um: even at the stiffest joint in this sweep the
spring is worth 0.38 mm, which is more than the encoder costs, and it is the one error a
calibration cannot touch - a calibration is measured at the torque it is measured at.

The resonance column is the part that is not an error at all. At 200 N m/rad the joint the
arm works hardest rings at 5.1 Hz with the rest of the arm locked. The rotor sits on the far
side of that spring, so it cannot move this frequency at all - what it adds is a second mode
above it, priced in the section below (`two_inertia_rows`). A spring below the loop's
bandwidth is a stability question; the millimetres above are the accuracy one.

The resonance column is the half of this that is not an accuracy number at all. `sqrt(K / M)` with `M`
the link-side inertia this model already has: at a few hundred newton-metres per radian the joint the
arm works hardest rings inside the bandwidth the encoder section uses, and a spring below the loop's
bandwidth is a stability question rather than a millimetre. The rotor does not pull that frequency
down - it sits on the far side of the spring and adds a mode above it instead, which the section below
works out.

## The rotor on the far side of the spring, which is a second mode rather than a slower one

The Limits say the motor side of the inertia is not modelled, and the compliance section above says in
its own prose that a reflected rotor "would pull the frequency down". Neither is right, and the second
one is worth correcting rather than extending: the rotor is not on the link's node. A harmonic drive's
compliance sits between the gearbox output and the arm, so the rotor is on the *far* side of the
spring, and a mass on the far side of a spring cannot slow the joint's own antiresonance - it adds a
mode above it. That pair is the whole of a two-inertia drive: the antiresonance is `sqrt(K / Jl)`, the
resonance is `sqrt(K (1/Jm + 1/Jl))` with `Jm = N^2 J_rotor`, and the gap between them is
`sqrt(1 + Jl/Jm)`.

```bash
python3 -c "from armlab import bench; print(bench.two_inertia_markdown(bench.two_inertia_rows()))"
```
```
| reduction | rotor | reflected to the joint | link | antiresonance | resonance | split | a rigid coupling would say |
| ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 1:1 | 100 g cm2 | 0.000 kg m2 | 0.1945 kg m2 | 11.4 Hz | 1591.6 Hz | 139.46 | 11.4 Hz |
| 1:1 | 500 g cm2 | 0.000 kg m2 | 0.1945 kg m2 | 11.4 Hz | 711.9 Hz | 62.37 | 11.4 Hz |
| 1:1 | 1000 g cm2 | 0.000 kg m2 | 0.1945 kg m2 | 11.4 Hz | 503.4 Hz | 44.11 | 11.4 Hz |
| 1:1 | 5000 g cm2 | 0.001 kg m2 | 0.1945 kg m2 | 11.4 Hz | 225.4 Hz | 19.75 | 11.4 Hz |
| 10:1 | 100 g cm2 | 0.001 kg m2 | 0.1945 kg m2 | 11.4 Hz | 159.6 Hz | 13.98 | 11.4 Hz |
| 10:1 | 500 g cm2 | 0.005 kg m2 | 0.1945 kg m2 | 11.4 Hz | 72.1 Hz | 6.32 | 11.3 Hz |
| 10:1 | 1000 g cm2 | 0.010 kg m2 | 0.1945 kg m2 | 11.4 Hz | 51.6 Hz | 4.52 | 11.1 Hz |
| 10:1 | 5000 g cm2 | 0.050 kg m2 | 0.1945 kg m2 | 11.4 Hz | 25.2 Hz | 2.21 | 10.2 Hz |
| 25:1 | 100 g cm2 | 0.006 kg m2 | 0.1945 kg m2 | 11.4 Hz | 64.7 Hz | 5.67 | 11.2 Hz |
| 25:1 | 500 g cm2 | 0.031 kg m2 | 0.1945 kg m2 | 11.4 Hz | 30.7 Hz | 2.69 | 10.6 Hz |
| 25:1 | 1000 g cm2 | 0.062 kg m2 | 0.1945 kg m2 | 11.4 Hz | 23.1 Hz | 2.03 | 9.9 Hz |
| 25:1 | 5000 g cm2 | 0.312 kg m2 | 0.1945 kg m2 | 11.4 Hz | 14.5 Hz | 1.27 | 7.1 Hz |
| 50:1 | 100 g cm2 | 0.025 kg m2 | 0.1945 kg m2 | 11.4 Hz | 33.8 Hz | 2.96 | 10.7 Hz |
| 50:1 | 500 g cm2 | 0.125 kg m2 | 0.1945 kg m2 | 11.4 Hz | 18.2 Hz | 1.60 | 8.9 Hz |
| 50:1 | 1000 g cm2 | 0.250 kg m2 | 0.1945 kg m2 | 11.4 Hz | 15.2 Hz | 1.33 | 7.5 Hz |
| 50:1 | 5000 g cm2 | 1.250 kg m2 | 0.1945 kg m2 | 11.4 Hz | 12.3 Hz | 1.07 | 4.2 Hz |
| 100:1 | 100 g cm2 | 0.100 kg m2 | 0.1945 kg m2 | 11.4 Hz | 19.6 Hz | 1.72 | 9.3 Hz |
| 100:1 | 500 g cm2 | 0.500 kg m2 | 0.1945 kg m2 | 11.4 Hz | 13.5 Hz | 1.18 | 6.0 Hz |
| 100:1 | 1000 g cm2 | 1.000 kg m2 | 0.1945 kg m2 | 11.4 Hz | 12.5 Hz | 1.09 | 4.6 Hz |
| 100:1 | 5000 g cm2 | 5.000 kg m2 | 0.1945 kg m2 | 11.4 Hz | 11.6 Hz | 1.02 | 2.2 Hz |

The antiresonance is 11.4 Hz in every row, because it is the joint's spring against the link
and the rotor sits on the far side of that spring, where it cannot change it. What the
reduction buys is the split above it. A 1000 g cm2 rotor direct-driven is 0.0005 of the
link's inertia, so the second mode is at 503 Hz and the drive is a motor on a soft joint;
the same rotor at 50:1 reflects 0.250 kg m2, 1.29 times the link, and the two modes collapse
to 11.4 and 15.2 Hz. So a gearbox does not lower the joint's resonance - it fills in the
notch above it, and past about 25:1 the pair is a single rigid body on the joint's spring.

The last column is the model this replaces. Adding the reflected rotor to the link's own
node - the obvious way to include it - gives 7.5 Hz at 50:1, 34% below the antiresonance and
nowhere near the resonance, because a mass on the same node can only slow the joint down
while a mass behind the spring adds a mode above it. Neither frequency is in the loop this
repository simulates: its bandwidth is 2 Hz, well under the 11.4 Hz antiresonance, so the
notch is a design constraint here only for an arm asked to run faster than its joint.
```

The antiresonance is 11.4 Hz in every row, which is the compliance section's number and not a
coincidence: it is the joint's spring against the link, and nothing on the other side of that spring
can enter it. What the reduction decides is how far above it the resonance sits. A 100 g cm2 rotor
direct-driven is a four-thousandth of this link's inertia, so the second mode is at 1591.6 Hz and the
motor is effectively on its own; the same rotor at 50:1 reflects 0.250 kg m2, 1.29 times the link, and
the two modes are 11.4 and 15.2 Hz. Past about 25:1 the drive is a single rigid body on the joint's
spring, and below it the notch is wide.

The last column is the model this replaces: putting the reflected rotor on the link's own node, which
is the obvious way to include it, gives 7.5 Hz at 50:1 - 34% below the antiresonance and nowhere near
the resonance. A mass on the same node can only slow the joint down; a mass behind the spring adds a
mode above it, and the two models do not agree in sign, let alone in size.

None of this is inside the loop this repository simulates: that loop runs at 2 Hz, well under the
11.4 Hz antiresonance, so the notch is a constraint here only for an arm asked to run faster than its
joint - which is exactly the arm a 50:1 gearbox with a stiff joint is built to be.

## The belt, which is a spring in series with the joint

The two-inertia section puts the rotor behind the joint's spring, and the joint-spring section assumes
that spring is 1000 N m/rad. Between a motor and a joint there is usually a belt, and a belt is another
spring in series - so which of the two is the joint's compliance depends on the belt, and nothing in
this repository knows which belt the design has. That is why this is a sweep and not a value: `EA` from
20 to 500 kN, the span of an HTD-5M belt across the widths a small arm would use, on the pulley radii
that fit this joint, 15 to 40 mm, over a 250 mm run.

`belt_stiffness_nm_per_rad` is `EA r^2 / L`: a joint rotation `q` stretches the belt by `r q`, so the
torque it takes is `EA r^2 q / L`. In series with the joint it is `k1 k2 / (k1 + k2)`, and the softer
of the two carries the deflection.

```bash
python3 -c "from armlab import bench; print(bench.belt_markdown(bench.belt_rows()))"
```
```
| belt EA | pulley radius | the belt's stiffness | in series with the joint | the belt's share of the compliance | resonance at 50:1 | the joint alone |
| ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 20 kN | 15 mm | 18 N m/rad | 18 N m/rad | 98% | 2.0 Hz | 15.2 Hz |
| 20 kN | 25 mm | 50 N m/rad | 48 N m/rad | 95% | 3.3 Hz | 15.2 Hz |
| 20 kN | 40 mm | 128 N m/rad | 113 N m/rad | 89% | 5.1 Hz | 15.2 Hz |
| 50 kN | 15 mm | 45 N m/rad | 43 N m/rad | 96% | 3.2 Hz | 15.2 Hz |
| 50 kN | 25 mm | 125 N m/rad | 111 N m/rad | 89% | 5.1 Hz | 15.2 Hz |
| 50 kN | 40 mm | 320 N m/rad | 242 N m/rad | 76% | 7.5 Hz | 15.2 Hz |
| 100 kN | 15 mm | 90 N m/rad | 83 N m/rad | 92% | 4.4 Hz | 15.2 Hz |
| 100 kN | 25 mm | 250 N m/rad | 200 N m/rad | 80% | 6.8 Hz | 15.2 Hz |
| 100 kN | 40 mm | 640 N m/rad | 390 N m/rad | 61% | 9.5 Hz | 15.2 Hz |
| 200 kN | 15 mm | 180 N m/rad | 153 N m/rad | 85% | 5.9 Hz | 15.2 Hz |
| 200 kN | 25 mm | 500 N m/rad | 333 N m/rad | 67% | 8.8 Hz | 15.2 Hz |
| 200 kN | 40 mm | 1280 N m/rad | 561 N m/rad | 44% | 11.4 Hz | 15.2 Hz |
| 500 kN | 15 mm | 450 N m/rad | 310 N m/rad | 69% | 8.5 Hz | 15.2 Hz |
| 500 kN | 25 mm | 1250 N m/rad | 556 N m/rad | 44% | 11.3 Hz | 15.2 Hz |
| 500 kN | 40 mm | 3200 N m/rad | 762 N m/rad | 24% | 13.3 Hz | 15.2 Hz |
```

The answer is not the one the sections above were written under. Over the whole range the belt is the
softer spring: its share of the compliance runs from 24% at the stiffest belt on the largest pulley to
98% at the softest on the smallest, and the 50:1 resonance falls from the joint's own 15.2 Hz to
between 2.0 and 13.3 Hz. A 100 kN belt on a 25 mm pulley - an ordinary small-arm choice - is
250 N m/rad against the joint's 1000, so it takes 80% of the deflection and puts the mode at 6.8 Hz,
less than half what the joint alone would give. The joint's own compliance is the second spring here,
not the first.

Both controls are checks: a belt stiff enough to be a rigid coupling returns the joint-only resonance
to six digits, and a zero-radius pulley has no torque stiffness at all. What is still missing is the
belt's own dynamics - a span mode and a tooth mesh, neither of which is here - and the tension it needs,
which is a design question that cannot be answered without the belt.

### The span's own mode, which is where a belt stops being a spring

The Limits say the belt's span mode and its tension are absent, and neither needs a measurement: a span
between two pulleys is a stretched string with its own transverse mode, `f = sqrt(T/mu) / (2L)`, and the
tension is the joint's rated torque over the pulley radius - 12 N m on a 25 mm pulley is 480 N. The mass
per metre is a belt's, which is supplied and swept like the stiffness above.

```bash
python3 -c "from armlab import bench; print(bench.belt_span_markdown(bench.belt_span_rows()))"
```
```
| tension in the tight span | belt mass per metre | span | the span's own mode | against the joint's 11.4 Hz |
| ---: | ---: | ---: | ---: | ---: |
| 480 N | 0.05 kg/m | 125 mm | 392 Hz | 34x |
| 480 N | 0.10 kg/m | 125 mm | 277 Hz | 24x |
| 480 N | 0.20 kg/m | 125 mm | 196 Hz | 17x |
| 240 N | 0.05 kg/m | 125 mm | 277 Hz | 24x |
| 240 N | 0.10 kg/m | 125 mm | 196 Hz | 17x |
| 240 N | 0.20 kg/m | 125 mm | 139 Hz | 12x |
| 120 N | 0.05 kg/m | 125 mm | 196 Hz | 17x |
| 120 N | 0.10 kg/m | 125 mm | 139 Hz | 12x |
| 120 N | 0.20 kg/m | 125 mm | 98 Hz | 9x |
| 60 N | 0.05 kg/m | 125 mm | 139 Hz | 12x |
| 60 N | 0.10 kg/m | 125 mm | 98 Hz | 9x |
| 60 N | 0.20 kg/m | 125 mm | 69 Hz | 6x |
| 30 N | 0.05 kg/m | 125 mm | 98 Hz | 9x |
| 30 N | 0.10 kg/m | 125 mm | 69 Hz | 6x |
| 30 N | 0.20 kg/m | 125 mm | 49 Hz | 4x |

Across the sweep the span's own mode runs from 49 Hz - a slack belt at 30 N on the heaviest
one - to 392 Hz, against the joint's 11.4 Hz mode and the 2.0 to 13.3 Hz the belt section
reports for the joint on a 50:1 drive. So over the range a drive actually runs at, the belt
is a spring and not a string: at the top of the sweep its transverse mode is 34 times the
joint's, which is why the stiffness section's single spring is the right model. The bottom
of the sweep is where that thins out - a slack belt on a heavy one is 4 times the joint's
mode rather than 34 - and the scaling is a square root, so halving the tension costs 29% of
the frequency and doubling the belt's mass the same. A slack belt is therefore the thing to
watch, not a heavy one, and a tensioned one never gets near the joint's own mode.
```

## The link as a spring, which is the last one not modelled

The Limits end the joint-spring story with "what is still not modelled is a flexible link: only the
joint is a spring". A link is a cantilever with the rest of the arm hanging off its end, so it has a
first bending mode and a static droop, and both come out of the geometry the collision model already
assumes: the capsule radius as the tube's outer radius, a 2 mm wall, aluminium at 70 GPa. Rayleigh's
method with a tip mass gives the mode, and the droop is the tip load's `m g L^3 / (3 E I)` plus the
link's own weight as a distributed load.

```bash
python3 -c "from armlab import bench; print(bench.link_bending_markdown(bench.link_bending_rows()))"
```
```
| link | length | tube | its own mass | the mass beyond it | bending frequency | droop at its tip |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| base column | 120 mm | 110 mm od | 0.22 kg | 1.50 kg | 1401 Hz | 0.0001 mm |
| upper arm | 300 mm | 90 mm od | 0.45 kg | 0.70 kg | 361 Hz | 0.0020 mm |
| forearm | 260 mm | 70 mm od | 0.30 kg | 0.30 kg | 448 Hz | 0.0014 mm |
| wrist housing | 80 mm | 60 mm od | 0.08 kg | 0.10 kg | 3662 Hz | 0.0000 mm |

The softest link is the upper arm at 361 Hz, and every one of them is far above the 11.4 Hz
the joint's own spring puts on this arm - so the joint is the spring and the link is a stiff
member hanging off it, which is the answer the two-inertia section's omission needed. The
droops are smaller still: 0.0036 mm at the tool for the four of them together, against the
3.76 mm the joint's own compliance puts there at 1000 N m/rad and the 0.002 mm a three-pose
calibration leaves. Link bending is the smallest of the four error sources in this file and
the only one no calibration could remove.

What would swap them is a link far more slender than this one: the upper arm's second moment
would have to fall by a factor of about 900, which for the same wall is an 11 mm tube
instead of a 90 mm one, before its bending mode reached the joint's 11.4 Hz. The place it
does come close is the direct-drive row of the two-inertia table: at 1:1 with a 100 g cm2
rotor that resonance is 1592 Hz and with a 5000 g cm2 one 225, so the first of those is
above the upper arm's 361 Hz and the second below it - a direct-drive arm is link-limited
before it is joint-limited, and a geared one is the other way round at every rotor in the
table. This arm is the geared case.
```

The answer is a bounded omission rather than an interesting one: the softest link is the upper arm at
361 Hz, thirty times the 11.4 Hz the joint's own spring puts on this arm, so the joint is the spring
and the link is a stiff member hanging off it. The droops say the same thing louder - 0.0036 mm at the
tool for all four links together, against the 3.76 mm the joint's compliance puts there at
1000 N m/rad and the 0.002 mm a three-pose calibration leaves. It is the smallest of the four error
sources in this file, and the only one no calibration could remove.

Where the two would swap is a link far more slender than this one, or a direct drive: at 1:1 with a
100 g cm2 rotor the two-inertia resonance is 1592 Hz, above the upper arm's 361, so a direct-drive arm
is link-limited before it is joint-limited. Every geared row in that table is below the link's mode,
which is why this arm is the joint-limited case and the omission costs it nothing.

What this still does not have is a flexible link's dynamics - the mode is a frequency and the droop is
a static number, not a state in the dynamics. The tool's own compliance is priced in the section below
(`tool_compliance_rows`): as an error it is 196 um at the worst setting in the sweep against the joint's
3.76 mm, so it is negligible there, but as a mode it is 36 Hz at the soft end, which is between the
joint's 11.4 Hz and the link's 361. The belt is in above. The coupling is still absent.

## The tool's own compliance, which is the other spring at the flange

The Limits end the spring story with the link and leave the tool out. A tool is a mass at a lever arm
from the flange, held by a gripper, a force sensor or a tool changer, and that is a second spring in
series with the joint's. It costs twice: statically, because the tool's own weight times its arm is a
moment its compliance turns into an angle, and dynamically, because the tool is a mass on that spring
with a mode of its own. Neither is measured here, so both are swept - the mass is a value, the arm and
the stiffness are ranges - and the stiffest row is the control.

```bash
python3 -c "from armlab import bench; print(bench.tool_compliance_markdown(bench.tool_compliance_rows()))"
```
```
| tool length | tool stiffness | tip error from the tool | the joint's own error against it | the tool's mode | the joint's mode | the tool's mode against it |
| ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 50 mm | 1000 N m/rad | 12.3 um | 307x smaller | 142 Hz | 11.4 Hz | 12.5x |
| 50 mm | 10000 N m/rad | 1.2 um | 3069x smaller | 450 Hz | 11.4 Hz | 39.5x |
| 50 mm | 100000 N m/rad | 0.1 um | 30692x smaller | 1424 Hz | 11.4 Hz | 124.9x |
| 50 mm | 1000000 N m/rad | 0.0 um | 306917x smaller | 4502 Hz | 11.4 Hz | 395.0x |
| 100 mm | 1000 N m/rad | 49.1 um | 77x smaller | 71 Hz | 11.4 Hz | 6.2x |
| 100 mm | 10000 N m/rad | 4.9 um | 767x smaller | 225 Hz | 11.4 Hz | 19.8x |
| 100 mm | 100000 N m/rad | 0.5 um | 7673x smaller | 712 Hz | 11.4 Hz | 62.5x |
| 100 mm | 1000000 N m/rad | 0.0 um | 76729x smaller | 2251 Hz | 11.4 Hz | 197.5x |
| 200 mm | 1000 N m/rad | 196.2 um | 19x smaller | 36 Hz | 11.4 Hz | 3.1x |
| 200 mm | 10000 N m/rad | 19.6 um | 192x smaller | 113 Hz | 11.4 Hz | 9.9x |
| 200 mm | 100000 N m/rad | 2.0 um | 1918x smaller | 356 Hz | 11.4 Hz | 31.2x |
| 200 mm | 1000000 N m/rad | 0.2 um | 19182x smaller | 1125 Hz | 11.4 Hz | 98.8x |

The stiffest row is the control: at 1000000 N m/rad the tool moves the tip by 0.2 um, which
is nothing, so anything the softer rows show is the tool and not the arithmetic. As an
accuracy term the tool is never the story - the worst row in the sweep, 200 mm on 1000 N
m/rad, is 19 times smaller than the 3.76 mm the joint's own 1000 N m/rad spring puts there,
and the tool is the one of the two you can change by choosing a different gripper. As a
dynamic term it is the other way round: at the softest and longest it resonates at 36 Hz,
3.1 times the joint's 11.4 Hz and below the 361 Hz the link's own bending gives, so a soft
tool is a mode between the joint spring and the structure - and it is the only mode in this
file that a gripper choice moves by a factor of a hundred. Which of the two halves matters
depends on the loop's bandwidth, which is a separate section; what is closed here is that
the tool's compliance is negligible as an error at any stiffness this sweep covers and is
not negligible as a mode at the soft end.
```

So the omission closes in one direction and not the other. As an accuracy term the tool is never the
story: the worst row in the sweep, 0.5 kg on a 200 mm arm through 1000 N m/rad, is 196 um, nineteen
times smaller than the 3.76 mm the joint's own spring puts at the tool, and the tool is the one of the
two a designer can change by choosing a different gripper. As a dynamic term it is the other way
round: the same row resonates at 36 Hz, above the joint's 11.4 Hz and below the 361 Hz the upper arm's
bending gives, so a soft tool is a mode between the joint spring and the structure - and it is the only
mode in this file a gripper choice moves by a factor of a hundred. Whether that mode matters is a
question about the loop's bandwidth, which is a section of its own. And the mode quoted there is
the tool with its flange held fixed, which is not a frequency this arm has: the section after the
arm's own modes puts the tool on the arm.


## The arm's own modes, which are not the joints' modes one at a time

The Limits say the coupling is still absent. The sections above price the joint's spring on its own
and the link's bending on its own, and each gives a number: 11.4 Hz of antiresonance and 15.2 Hz of
resonance at 50:1, 361 Hz for the upper arm's bending, 36 Hz for a soft tool. None of them is a mode
of the arm. A flexible-joint arm is a chain of springs between six motor inertias and six links, and
its modes are the eigenvalues of that chain - the arm's inertia matrix has off-diagonal terms, and
they couple every joint to every other one.

```bash
python3 -c "from armlab import bench; print(bench.arm_mode_markdown(bench.arm_mode_rows()))"
```
```
| mode | the arm's own mode | the same assembly with the inertia matrix diagonal | the coupling moves it by |
| ---: | ---: | ---: | ---: |
| 1 | 11.41 Hz | 11.41 Hz | -0.0% |
| 2 | 14.71 Hz | 15.20 Hz | -3.3% |
| 3 | 71.80 Hz | 30.72 Hz | +133.8% |
| 4 | 202.80 Hz | 196.76 Hz | +3.1% |
| 5 | 416.85 Hz | 419.53 Hz | -0.6% |
| 6 | 1343.69 Hz | 1258.27 Hz | +6.8% |
```

The second column is the control, and it is the per-joint model: the same assembly with the arm's
inertia matrix replaced by its diagonal is six independent single-joint problems, and it returns
exactly the numbers the other sections print - 11.41 Hz of antiresonance, 15.20 Hz of resonance,
then 30.72, 196.76, 419.53 and 1258.27 Hz, which are joints 3, 5, 4 and 6 each against its own
inertia. So the column is what the file used to be able to say, and the first column is the arm.

The lowest row is a correction to the table above as well as to the coupling. Joint 1's stator is
bolted to the pedestal, so its motor cannot move and its mode is the antiresonance, 11.41 Hz - the
15.2 Hz resonance the two-inertia section prints for it is a mode of nothing, because it needs that
motor to move. Joints 2 to 6 have their stators on the arm, which does move, so their resonances are
real and they are the rows above 15 Hz.

What the coupling is worth depends entirely on which mode. The lowest two barely move: 11.41 Hz is
the motors standing still and is unchanged to the digit, and 15.20 becomes 14.71, 3.3% lower. The
third is a different number: 30.72 Hz on its own becomes 71.80 Hz, 2.3 times higher, because a motion
that looks like joint 3 alone in the per-joint model drags the wrist through the coupled inertia and
is resisted by it. A loop whose bandwidth sits between those two numbers is inside a mode the
per-joint table does not show, and the per-joint table is what a designer reading this file would
have used.

What it does not do. This is a linear eigenproblem at one pose, with no gravity, no damping and no
controller - the same idealisation the two-inertia section works in, so the numbers are comparable to
it and not to a measured frequency response. Five of the assembly's eleven modes come out at zero and
are not reported: they are the distal links swinging about their own axes with every spring
undeflected, which is a free motion of a serial arm and is what the controller and gravity are for.
The pose matters, since the inertia matrix is a function of it; the design move's start is used
because it is the pose the other tables in this file use.


## The tool on the arm, which is where its mode actually sits

The compliance section gives the tool a mode of `sqrt(k / J)` and the arm's own modes give the arm six
frequencies, and neither is the number a loop has to avoid. The tool's mode is computed with the flange
held fixed. The flange is the sixth link: it is on the far side of joint 6's spring, it has the wrist's
inertia behind it, and it gives way. The two springs are in series, so the tool's mode on the arm is
always lower than the tool's mode on its own, and how much lower is the arm.

The assembly is the same one the section above solves - the arm's flexible-joint chain - with one more
coordinate hung off the last link on the tool's own spring. The control is the same chain with no tool:
its six frequencies have to come back unchanged.

```bash
python3 -c "from armlab import bench; print(bench.tool_mode_markdown(bench.tool_mode_rows()))"
```
```
| the tool's inertia | the mount's stiffness | the tool's mode on its own | the same tool on the arm | the arm pulls it by | the arm's own third mode |
| ---: | ---: | ---: | ---: | ---: | ---: |
| 1.25 g m2 | 1e+03 N m/rad | 142.35 Hz | 100.75 Hz | -29.2% | 71.80 Hz |
| 1.25 g m2 | 1e+04 N m/rad | 450.16 Hz | 135.35 Hz | -69.9% | 71.80 Hz |
| 1.25 g m2 | 1e+05 N m/rad | 1423.53 Hz | 141.11 Hz | -90.1% | 71.80 Hz |
| 1.25 g m2 | 1e+06 N m/rad | 4501.58 Hz | 141.73 Hz | -96.9% | 71.80 Hz |
| 5.00 g m2 | 1e+03 N m/rad | 71.18 Hz | 50.81 Hz | -28.6% | 71.80 Hz |
| 5.00 g m2 | 1e+04 N m/rad | 225.08 Hz | 68.45 Hz | -69.6% | 71.80 Hz |
| 5.00 g m2 | 1e+05 N m/rad | 711.76 Hz | 71.42 Hz | -90.0% | 71.80 Hz |
| 5.00 g m2 | 1e+06 N m/rad | 2250.79 Hz | 71.74 Hz | -96.8% | 71.80 Hz |
| 20.00 g m2 | 1e+03 N m/rad | 35.59 Hz | 26.15 Hz | -26.5% | 71.80 Hz |
| 20.00 g m2 | 1e+04 N m/rad | 112.54 Hz | 35.25 Hz | -68.7% | 71.80 Hz |
| 20.00 g m2 | 1e+05 N m/rad | 355.88 Hz | 36.79 Hz | -89.7% | 71.80 Hz |
| 20.00 g m2 | 1e+06 N m/rad | 1125.40 Hz | 36.95 Hz | -96.7% | 71.80 Hz |

The third column is the compliance section's number and the fourth is the arm's, and they
are not the same number: on its own the tool's mode has the flange held fixed, and the
flange is joint 6's spring with the wrist's inertia behind it, so the two springs are in
series and the arm always pulls the mode down. The heaviest tool on the softest mount is
35.59 Hz on its own and 26.15 Hz on the arm, 27% lower. The stiff end is where it matters
most, because the table above reads as though a stiff tool has no mode to worry about: the
heaviest tool on 1e+06 N m/rad is 1125.40 Hz alone and 36.95 Hz on the arm, and the lightest
is 4501.58 alone against 141.73 Hz. A mount above about 1e5 N m/rad buys almost nothing,
because what limits the mode from there on is the flange, not the gripper - which is the one
thing in this file a gripper choice cannot fix. So the honest statement of the compliance
section's dynamic half is a ceiling, not a mode: 26 to 142 Hz over the whole sweep, whatever
the mount, and the heaviest tool sits at 26.15 Hz, between the arm's own first mode at 11.41
and its third at 71.80 Hz.
```

The stiff end is the correction. The compliance table's stiffest rows give the tool a mode of 1125 to
4502 Hz, which reads as out of the way, and on the arm the same tools sit at 37 to 142 Hz. A mount
above about 1e5 N m/rad buys almost nothing - the heaviest tool goes from 36.79 to 36.95 Hz for ten
times the mount stiffness - because from there on it is the flange that limits the mode and not the
gripper, and the flange is not something a tool choice changes. The soft end is the smaller correction
but it is the one with a consequence: the heaviest tool at 1000 N m/rad is 35.59 Hz on its own and
26.15 Hz on the arm, which puts it between the arm's own first mode at 11.41 Hz and its third at 71.80
Hz, in a band the per-joint tables in this file do not fill.

What it does not do. This is still the linear eigenproblem at one pose, so the tool is a rigid body on
a linear spring and a real gripper's backlash, its own damping and the friction in a tool changer are
not here. The tool is taken as a mass at a lever from the flange, which is the same idealisation the
compliance section makes, so the two are comparable and neither is a measurement. The pose is the
design move's start, as everywhere else in this file.


## Reproduce it

```bash
python3 -m armlab bench          # every number above, writes results/bench.json and bench.md
python3 -m armlab solve 0.30 0.0 0.45 --pitch -70 --yaw 200
python3 -m armlab fk 0 0.4 -0.9 0 0.6 0
python3 -m armlab reach --n 61
python3 -m armlab timing 0 0.3 -0.4 0 0.5 0   1.2 -0.5 0.9 0.6 -0.3 1.1
python3 -m armlab timing 0 0.3 -0.4 0 0.5 0   1.2 -0.5 0.9 0.6 -0.3 1.1 --torque --payload 1.2
python3 tools/torque_scale.py    # the payload table, from the computation
python3 -m armlab torque --payload-sweep
python3 -m armlab dyn --move 0 0 0 0 0 0 0.6 -0.5 0.7 0.4 -0.3 0.5
python3 -m armlab path --circle 0.28 0.0 0.40 0.08 --feed 0.05 --points 81 --margin 0.02
python3 -m armlab path --waypoints 0.30 0 0.10 0.30 0 0.30 0.10 0 0.30 --points 11 --margin 0.01 --down
python3 -m armlab path --line -0.22 0.02 0.05 0.22 0.02 0.05 --points 5 --down --margin 0.01 --refine
python3 -m armlab collide --sweep --poses 2000
python3 -m armlab sweep --nx 49 --nz 31
python3 -m armlab urdf --out arm.urdf --check-q 0.3 -0.4 0.7 1.1 -0.5 0.2   # the export, checked against the model
python3 -m armlab urdf --friction 0.02 --friction-viscous 0.01 --out arm.urdf   # with the friction written in
python3 -m armlab gearbox --write results/gearbox.json   # what a gearbox costs the same move
python3 -m armlab track          # the same move with a closed loop, tool error in mm
python3 -m armlab motor-shape --json > results/motor_shape.json   # the motor curve's shape
python3 tests/test_armlab.py     # 207 tests, no pytest needed
python3 tests/test_armlab.py --part 2/6   # one slice; any n works, so pick n to fit your window
python3 tools/parity_check.py    # browser engine against the Python solver (needs node)
python3 tools/make_figures.py    # rebuild every figure and the animation from results/
python3 tools/build_demo.py      # rebuild the demo page from the engine and results/
python3 tools/make_screenshot.py # re-capture results/demo_screenshot.png (needs headless Chrome)
```

The check that these are the numbers the current code produces: clone the repository, run the
generator above, and require `git status` empty. Nothing here is cached, so that re-simulates
every number rather than replaying a saved file.


The benchmark takes about 25 seconds and needs numpy and matplotlib, nothing else. `make_figures.py` now spends about 35 seconds of its run on the stroke sweep, which is the one figure that is a computation rather than a redraw. `armlab gearbox` spends about 30 seconds on its bisections, which is what it costs to price the rotor's inertia and the mesh's efficiency separately instead of quoting one number for both.

Nothing committed here is a wall-clock measurement. Step 1 prints `closed form per solve`, `numeric
per solve` and `Levenberg-Marquardt per solve` in your own milliseconds, and drops all three before
`results/bench.json` and `results/bench.md` are written, so the tree stays clean and the file a fresh
clone has to reproduce contains only numbers the code can produce again. The ratio between the two
solvers is committed as a band (`speedup_band`: over 10x, over 100x or under 10x) rather than a
number: a committed 35x moved to 30x between two runs of the same code on the same machine, so the
exact figure was a claim the generator could not keep. Every field of `bench.json` is deterministic
now, and step 5 rebuilds all thirteen figures and the animation byte for byte. The Limits section
still says the milliseconds in the run's own output are one machine, one run; the band is the part
that means something.

`.github/workflows/ci.yml` is what holds this to the text: six jobs run the suite as its six slices,
one runs the parity check under node, and one runs the writing steps of the block above and then
requires `git status` empty. The screenshot is the single exception - it needs the runner's Chrome and
a PNG's bytes move with the browser version - so CI requires the capture to succeed and produce a PNG
over 50 kB rather than comparing it.

## Layout

```
armlab/robot.py            geometry, forward kinematics twice, Jacobian, joint limits
armlab/ik.py               closed form (8 branches), damped least squares, branch choice
armlab/timing.py           time scaling: trapezoidal profile under per-joint speed and acceleration limits
armlab/dynamics.py         gravity torque, mass matrix, velocity term, inverse dynamics, payload sweep
armlab/path.py             Cartesian line and circle following, branch continuity, feed-rate check
armlab/collision.py        capsule clearances: self-collision, the floor, and the sweep
armlab/bench.py            the measurements: round trip, seeds, reachability, singularity, timing
armlab/pathsweep.py        the path layer at scale: sweep a stroke over a slice and count
armlab/control.py       the same move with a closed loop: PD plus gravity, and computed torque
armlab/thermal.py          the limit the torque limits leave out: winding heat and the duty cycle it allows
armlab/cable.py            a cable with a service loop per joint, and why it is a scaled box
armlab/urdf.py             the same six-joint chain as a URDF, with the file checked against the model
armlab/__main__.py         CLI: fk, solve, bench, reach, timing, smooth, torque, dyn, path, sweep, collide, urdf,
                           calibrate, offsets, encoder, thermal
demo/engine.js             the same kinematics in JavaScript, used by the page
demo/index.html            the interactive page, no build step
results/bench.json         every number in this README, with the poses behind it
results/bench.md           the same, as tables
results/*.png, *.gif       figures and the animation, all regenerated from bench.json
docs/                      hand-drawn diagrams for this README
tests/test_armlab.py       runs without pytest
tools/                     figure, animation, demo and screenshot generators, parity check
```

## Licence

Code licence: MIT, see [LICENSE](LICENSE). Nothing in
this repository is derived from third-party data or code: the geometry is textbook, the numbers are
produced by the code in it.
