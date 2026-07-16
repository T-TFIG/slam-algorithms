# cartographer_reinvented — Design, Debugging Journey, and Results

## What this is

A from-scratch 2D SLAM system for a mecanum-wheeled assistive robot (ROS2 Humble,
Gazebo simulation), built to run against a live lidar + odometry stream and produce
a corrected pose and occupancy map in real time.

**Naming note:** despite the package name, this is *not* a reimplementation of
Google Cartographer. It combines two distinct, named, published approaches:

- **Front-end (scan matching):** a **Hector SLAM**–style matcher (Kohlbrecher et al.,
  2011) — Gauss-Newton optimization against a bilinearly-interpolated occupancy
  grid, refined through a coarse-to-fine resolution pyramid.
- **Back-end (mapping/consistency):** **graph-based SLAM** (Grisetti et al.'s
  survey is the standard reference) — local submaps stitched together by a
  pose graph, corrected via loop closure. This is the same *category* Cartographer
  belongs to, but without Cartographer's defining algorithms (branch-and-bound
  correlative matching, Ceres-based optimization, propagated covariance).

## Architecture at a glance

- `OccupancyGrid` — log-odds grid, bilinear interpolation, Gauss-Newton scan
  matcher with a correlative-search recovery fallback.
- `Submap` / `SubmapManager` — local submaps with independent, recentered
  origins; rate-limited `map -> odom` correction; fast-turn protection.
- `PoseGraph` / `LoopClosureDetector` — sequential + loop-closure edges, dense
  Gauss-Newton pose-graph optimization, retroactive submap realignment.

## The debugging journey

Each of these was found empirically — from watching the robot's behavior, not
from code review alone — and confirmed with real ground-truth-vs-estimate
measurements before and after the fix.

### 1. TF frame ownership mismatch
Two odometry estimators ran simultaneously for comparison (`pure_encoder_estimator`,
raw wheel odometry; `ekf_estimator`, gyro-fused). The SLAM node consumed the
EKF-fused topic for its math, but the *raw encoder* estimator owned the live
`odom -> base_footprint` TF transform that rviz actually rendered through.
**Symptom:** the built map was internally correct, but the rendered laser/robot
position visibly diverged from it, worse the farther the robot drove — two
independently-drifting pose estimates, silently mismatched.
**Fix:** made the EKF estimator own the canonical `odom`/`base_footprint`
frame names; renamed the raw encoder output to `odom_raw`/`base_footprint_raw`
for comparison purposes only.

### 2. Fixed-window submap architecture
Every submap was constructed with an identical, hardcoded origin
(`-(size*resolution)/2`, always centered at world (0,0)) — submaps were
repeated snapshots of the same absolute patch of world, not local windows
following the robot. Long-range, pose-error-amplified lidar hits got baked
permanently into whatever fixed window was active; once frozen, that error
could never be corrected.
**Fix:** recentered each new submap's origin on the robot's pose at spawn
time, snapped to the shared resolution lattice (so overlapping submaps stay
pixel-aligned instead of blurring at different sub-cell phases). Decoupled
the published `/map`'s fixed extent from submap size so the total explorable
area didn't shrink as a side effect.

### 3. Anchor-submap selection and rollover cadence
Two follow-on bugs surfaced once submaps recentered: (a) scan-matching always
targeted the *oldest* active submap, which — now that submaps move — could be
centered well behind the robot; (b) submap rollover was purely scan-count
triggered, with no relationship to submap size, so a small submap could be
outrun by the robot before a fresh one spawned.
**Fix:** prefer the newest non-frozen submap once it has enough scans; added
a distance-based rollover trigger alongside the scan-count one.

### 4. Scan matcher local minima during fast turns
`localization()` is pure local Gauss-Newton — it only refines from wherever
it's seeded. During fast rotation (~1+ rad/s), the odometry seed can land
outside the matcher's convergence basin, and GN converges smoothly to a
*wrong* minimum instead of failing. Measured: match-quality scores crashing
to 0.03–0.5 during hard spins.
**Fix (first attempt, informative failure):** an always-on correlative
(grid-search) pre-step before every Gauss-Newton pass. This measurably made
things *worse* — the coarse, max-pooled pyramid levels are dilated/blurred,
so a wrong position can score deceptively well there and drag an
already-good seed off course before GN gets a chance.
**Fix (working version):** run plain Gauss-Newton first, exactly as before;
only fall back to the wider correlative search if that result's own score is
bad, and only keep the recovery attempt if it *provably* scores better than
the plain attempt on the full-resolution grid.

### 5. Match-quality gating and a death-spiral bug
Added a single score threshold to reject bad matches — but coupled two
decisions that need to be independent: whether to trust a match for *pose
correction*, and whether to write it into the *map*. After a fast turn, the
correction needs several mediocre-but-improving matches to converge back;
those same matches were also being written into the map, permanently
smearing/doubling walls. Once the map was poisoned, even the true pose
couldn't score well anymore — the correction froze, everything got rejected,
and the map stopped updating entirely.
**Fix:** two independent thresholds — a lenient one that lets pose correction
keep converging from imperfect matches, and a strict one so only
high-confidence scans ever touch the map. Also distinguished "no reference
data to compare against" (common in open areas with a small submap — not
evidence of a bad pose) from "compared and it looks wrong" (real evidence) —
these need opposite treatment.

### 6. Free-space carving erasing thin obstacles
Sparse/thin obstacles ("dot" walls) were vanishing over time. The sensor
model's hit/miss weights (`L_OCC`/`L_FREE`) were only ~2:1 asymmetric — a
thinly-observed obstacle (few hits) was fragile against repeated free-space
carving from other viewing angles as the robot moved around it.
**Fix:** widened the asymmetry to ~4:1 (Cartographer-style gentle misses),
so hits count meaningfully more than misses.

### 7. Heading random walk ("bent map")
The deepest root cause. Individually-tiny per-scan heading refinements from
the scan matcher integrate over a long drive into a real rotation of the
whole map frame — measured 6° accumulated over one loop, while the gyro-fused
odometry's own heading stayed within 0.7° through the same maneuvers. No
amount of gating or threshold tuning fixes a random walk of small steps.
**Fix:** the heading component of the persisted `map -> odom` correction now
decays back toward the gyro-fused heading with a slow time constant, while
the matcher retains full authority over position (where the gyro can't
help — that's the encoders' failure mode, not the gyro's).

### 8. Retroactive submap realignment
Previously, a loop closure corrected only the *live* pose; every
already-painted submap kept its accumulated drift offset in the merged
`/map` forever — this residue *was* the persistent thick/doubled-wall
appearance. Made possible only by fix #2 (submaps now have independent
origins, so moving one is a free float update, not a pixel-warping problem):
**Fix:** when a loop closure optimizes the pose graph, every submap's origin
is shifted by its node's correction delta, so the map physically heals
instead of keeping stale offsets baked in forever.

### 9. Confidence-weighted pose correction (Kalman-gain-style)
Final refinement, user-proposed: replaced the binary accept/reject cliff on
pose correction with a continuous gain derived from match score — a 0.85
match applies its full correction, a 0.5 match applies a fraction of it,
below a floor it applies none. Not true Kalman math (the score isn't a
calibrated covariance), but the same underlying principle: trust
proportional to confidence, not a hard cutoff.

## Measured results

Ground truth vs. each pose source, over a real driving loop with several
turns:

| Source | Position error | Heading error |
|---|---|---|
| Raw encoder odometry | 22.5 m | 156.6° |
| EKF (gyro + encoder, no lidar) | 1.36 m | 0.03° |
| **This SLAM system** | **0.30 m** | **0.39°** |

The EKF's own numbers are the cleanest evidence for *why* each fix mattered:
gyro heading is excellent on its own, so heading error belonged to the scan
matcher accumulating error, not the sensor. Position drifts on dead-reckoning
alone (mecanum slip), so position correction genuinely needed to come from
the lidar. The final system improves position 4.5x over the EKF baseline
while keeping heading at effectively noise level.

## Known limitations / not yet done

- No true branch-and-bound correlative matching (Cartographer's actual
  front-end algorithm) — only a fallback-only grid search, deliberately
  simpler and unproven to scale as well.
- No real covariance — match confidence is a heuristic average-probability
  score, not derived from the Gauss-Newton Hessian.
- The scan-matcher pose doesn't feed back into the EKF's own prediction
  (`/odom_fused` plumbing exists but isn't wired up) — lidar correction
  affects the map/display, not the dead-reckoning prior between scans.
- Retroactive submap realignment is translation-only; measured rotation
  components at loop closure (0.001–0.013 rad) are small but nonzero.

## Methodology note

Nearly every fix in this list was found the same way: a specific, described
symptom ("the wall gets thicker when turning," "small dots disappear," "the
map bends over a long drive"), traced to a concrete mechanism by comparing
logged match scores / ground truth / odometry sources against each other,
fixed, and re-measured on the same test before being called done. Several
apparent "fixes" (the always-on correlative search, an iteration-count
increase) were caught as regressions by this same discipline before being
kept — the value was in measuring, not assuming.
