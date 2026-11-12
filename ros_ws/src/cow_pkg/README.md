# Cow movement models

Choose **Original** or **Improved local interactions** in the simulation scenario
editor. New scenarios start with Improved; saved scenarios and recordings without
a selection use Original. The choice is saved with every queued experiment and
retained by reruns. Speed limits apply to both controllers.

With **Improved local interactions** selected, the scenario editor's
**Interaction forces** section exposes drone push, cow attraction, cow separation,
cow following, and the combined attraction/following cap. Values are relative
strengths; zero disables the corresponding interaction. Speed limits and body
clearance remain independent. Save a scenario and start a new run to apply
changes; no rebuild is needed for these scenario settings.

The API and batch JSON accept the same values under `cow_forces`:

```json
"cow_forces": {
  "drone_force": 3.6,
  "attraction_force": 0.25,
  "separation_force": 0.6,
  "following_gain": 0.3,
  "social_cap": 0.3
}
```

Each run saves its effective strengths and frozen configuration. Reruns use the
original frozen strengths, including older recordings without `cow_forces`.
Older saved scenarios without explicit strengths use the installed defaults
when starting a new run or being edited. These controls apply to Improved;
Original retains its existing interaction model.

For native ROS launches:

```bash
ros2 launch sjtu_drone_bringup bringup.launch.py cow_behavior:=original
ros2 launch sjtu_drone_bringup bringup.launch.py cow_behavior:=local_interactions
```

The XML equivalent is `cow_behavior="local_interactions"` on `<runtime>` in the
simulation configuration. An explicit launch argument overrides that selection.
Original remains the existing `repeller` executable and its unmodified
[interaction](cow_pkg/interaction.py), [motion](cow_pkg/motion.py), and
[configuration](config/cow_config.xml). Improved runs `local_repeller` with the
same ROS pose inputs, command outputs, speed caps, and completion stop signal.
It uses only local cow and drone observations, with identical deterministic rules
for every cow. There is no destination vector in this behavior.

## Implementation and defaults

The pure [local_behavior.py](cow_pkg/local_behavior.py) computes one synchronous
update. [local_repeller_node.py](cow_pkg/local_repeller_node.py) supplies measured
poses/velocities and publishes commands. Improved parameters are in
[local_behavior.xml](config/local_behavior.xml); the original configuration still
supplies speed caps and heading gains. Improved translation uses full-speed force
**1.0** independently of the original controller's normalization setting.

The cow above each TurtleBot has its own physical collision box, not just a
visual mesh. The included `cow_tdf` model uses a 2.0 × 0.8 × 1.5 m box, matching
this controller's horizontal body dimensions. Its visual mesh is about 2.24 m
long and extends beyond the front of that box; visual intersection alone does
not establish physical contact. Inspect Gazebo contact messages when diagnosing
physics blockage rather than treating the TurtleBot's small base as the cow body.

| Part of code | Calculation and initial defaults | Evidence |
|---|---|---|
| `commands`: drone pressure | `3.6*S((6-d)/4)` away from each drone, with `S(x)=3x²-2x³` clamped to [0,1]. Sum and cap at 3.6. | D1, D2: qualitative response; curve and values are engineering choices. |
| `commands`: attraction | Zero through 4 m; smoothstep rise to 8 m and fall to zero at 18.5 m. Average active vectors; maximum 0.25. | C1: social association; distances/curve are engineering choices. |
| `commands`: following | Mean measured velocity of moving neighbors within 6 m, divided by speed cap and multiplied by 0.3. Ignore speeds below 0.02 m/s. | C2: coordinated movement; this equation is an approximation. |
| `commands`: short-range separation | Below the preferred 0.15 m body gap, apply `0.6*S((0.15-gap)/0.15)` along the separating normal, away from the neighbor. Cap the sum at 0.6; zero outside this zone. | M1: local avoidance priority; coefficient and curve are engineering choices. |
| `capped`: social aggregation | Cap attraction plus following together at 0.3. Preserve weak vector magnitudes. | Engineering choice to avoid herd-size-dependent strength. |
| `rectangle_gap`, `swept_gap` and braking in `commands` | Four separating axes for 2.0 × 0.8 m bodies. Preferred spacing is 0.15 m; hard clearance is 0.03 m. Check both cows' proposed motion throughout the next update, with 0.5 m/s² braking. | M1: avoidance priority; geometry/braking are engineering choices. |
| Movement conversion in `commands` | Forward speed is `speed_cap*min(force,1)*max(0,cos(heading_error))`; backward yielding is capped at 0.1 m/s. Steering has a separate force scale of 0.1; heading gains/deadband come from original motion configuration. Ordinary acceleration and braking are limited to 0.5 m/s². | Engineering choices addressing sluggish turning and abrupt commands. |

An isolated aligned cow with a drone maintained behind it requests these speeds
after acceleration settles (default speed cap 0.5 m/s):

| Drone distance | Pressure | Walking command |
|---|---:|---:|
| 2 m | 3.6 | 0.5 m/s |
| 3 m | 3.0375 | 0.5 m/s |
| 4 m | 1.8 | 0.5 m/s |
| 5 m | 0.5625 | 0.28125 m/s |
| 5.5 m | 0.1546875 | 0.07734375 m/s |
| 6 m | 0 | 0 |

An additional per-update closing-speed bound reserves half the remaining hard
clearance gap for each cow. The preferred 0.15 m spacing is a separation cue,
not an absolute turning barrier. Safe turns may use the space inside that margin.

When facing away from the requested movement, a cow may take backward steps
up to 0.1 m/s while turning. This engineering recovery rule lets closely spaced
cows yield room when an in-place turn is blocked. Forward and backward commands
use the same clearance checks. When a requested turn and walking are both blocked,
a cow may also yield longitudinally at up to 0.1 m/s, choosing the direction that
opens the nearest neighbor's separating gap. Tangential steps use the neighbor's
longitudinal position to stagger the bodies. For exactly side-by-side cows, stable name order
selects opposite yielding directions so they stagger instead of freezing together.
This is a local recovery rule, without detour planning or a destination vector.

Collision checks try the requested motion, reduced speed, and reduced turns when
another body blocks movement. They override ordinary acceleration smoothing.
Commands are accepted in stable name order: already accepted neighbors use their
new commands, and remaining neighbors are provisionally stationary. Every later
acceptance checks the joint motion, preventing two turns from using the same gap.
For straight motion, all four separating axes bound relative translation over the
whole tick. Turns use four interval midpoints plus conservative projected
translation/corner-travel bounds. Tangential travel does not consume the gap.
These checks cover the full control interval, rather than just its endpoint. Positive gaps
already below 0.03 m must not shrink further; existing overlaps hold position and
need correction in starting positions. Symmetric drone pressure can cancel.
The order gives deterministic priority, not equal right of way. The swept-body
bound assumes constant-twist commands over one tick; Gazebo inertia, latency,
and arbitrary initial conditions still require runtime validation.

## Literature and relationship to the code

The excerpts below are short source passages, followed by what they support and
what they do not establish. Exact force coefficients, collision margins, steering
gains, and interaction distances have **not** been fitted to cattle measurements.
Identical responses omit real individual and social differences.

### C1 — Attraction and local social interactions

Xu et al. (2020), *Analysis of Cattle Social Transitional Behaviour: Attraction and
Repulsion*, Sensors 20(18), 5340.
[Article and DOI](https://doi.org/10.3390/s20185340) ·
[Full text](https://pmc.ncbi.nlm.nih.gov/articles/PMC7570944/).
Relevant parts: §4 Results, §5 Discussion, §6 Conclusions.

> Social networks were present in the small herd of cattle

The study identifies associations and avoidance in ten yearlings observed during
a short competitive-feeding experiment. This supports local social interactions
in the attraction calculation. It does not establish a universal attraction
curve, 4 m comfort distance, or 18.5 m cutoff. Equal pair weights are a deliberate
simplification; inferred associations are not physical Newtonian forces.

### C2 — Following the movement of nearby cows

Šárová et al. (2010), *Graded leadership by dominant animals in a herd of female
beef cattle on pasture*, Animal Behaviour 79, 1037–1045.
[Authors' institute publication and abstract](https://vuzv.cz/publikace/graded-leadership-by-dominant-animals-in-a-herd-of-female-beef-cattle-on-pasture/).
Relevant part: abstract/results describing travel alignment in 15 tracked cows.

> more aligned both with their nearest neighbours and with the whole herd

This supports using local movement information in `commands` rather than only
position-based attraction. Our small velocity-following term approximates this;
it does not reproduce dominance or establish that cattle average all neighbors
with equal weights. Stationary body orientation alone does not initiate walking.

### D1 — Local responses to nearby drones

Zhang and Wang (2022), *UAV Grazing Research*, Journal of Global Change Data &
Discovery 6(3), 487–500, DOI 10.3974/geodp.2022.03.20.
[Study](https://www.geodoi.ac.cn/WebEn/paper.aspx?Id=aaae6108-d871-4303-9618-5bca83437c31).
Relevant parts: §3.3 UAV Herding Cattle and Table 5.

> when the herd leaves the noise range of the UAV for a certain distance, the herd decelerates.

The exploratory observations describe local retreat and effects propagating from
rear cows toward others. They motivate bounded drone response and local following.
They do not measure our smoothstep pressure law or validate simple vector addition
for several drones. The controller currently uses horizontal separation only.

### D2 — Limits of assigning a universal drone force

Abdulai, Sama and Jackson (2021), *A preliminary study of the physiological and
behavioral response of beef cattle to unmanned aerial vehicles (UAVs)*, Applied
Animal Behaviour Science 241, 105355.
[Article](https://doi.org/10.1016/j.applanim.2021.105355).
Relevant parts: abstract and highlights about flights at 9 m above ground.

> unlikely to elicit significant changes in beef cattle heart rate and movement rate

Responses depend on flight conditions and animals; drone proximity does not always
cause walking. The improved simulation intentionally offers a responsive herding
model. Its 6 m horizontal range and pressure settings are simulation defaults,
not experimentally established cattle constants.

### M1 — Collision avoidance takes priority

Couzin et al. (2002), *Collective Memory and Spatial Sorting in Animal Groups*,
Journal of Theoretical Biology 218, 1–11.
[Paper](https://jmvidal.cse.sc.edu/library/couzin02a.pdf) ·
[DOI](https://doi.org/10.1006/jtbi.2002.3065).
Relevant parts: printed pp. 2–3, Behavioral Rules.

> This rule has the highest priority

This refers to minimum-distance avoidance in a general animal-group model,
primarily framed around fish and birds. It motivates prioritizing collision
avoidance over attraction and drone response. It is not cattle-specific evidence
for our rectangle approximation or braking equation. In this implementation,
collision avoidance constrains commands and adds a short-range separation response,
without long-range repulsion.

## Cost, limitations, and validation

On the development host, 25 updates with 100 cows and 16 drones gave
95th-percentile times of 1.95 ms (10 m grid spacing), 14.03 ms (2.5 m spacing),
and 23.09 ms (1 m spacing, including overlaps). The update budget is 200 ms.
These local measurements include swept-body checks and are not portable timing
guarantees.

Updates run at 5 Hz. Each unordered cow pair is considered once; squared-distance
checks discard distant pairs before calculating square roots or body geometry.
Headings are cached once per cow. There is no path planner, numerical
optimizer, spatial index, or per-cow random process. With 100 cows there are 4,950
pair checks per update; drone work is at most 1,600 distance checks for 16 drones.

Run inside the ROS container after sourcing its workspace:

```bash
cd /ros2_ws
.test_lab_venv/bin/python -m pytest -q src/cow_pkg/test/test_local_behavior.py
.test_lab_venv/bin/python -m pytest -q src/cow_pkg/test/test_interaction.py src/cow_pkg/test/test_motion.py src/cow_pkg/test/test_repeller_forces.py
```

Behavioral tests cover pushing speed, comfortable spacing, finite-range grouping,
following, head-on braking, waiting/resumption, orientation-dependent clearance,
joint turn sweeps, overlap holds, and input order. Regression checks replay the
recorded three-cow clearance deadlock and require every cow to make sustained
progress under maintained drone pressure, as well as avoiding overlap. A separate
test requires stationary side-by-side cows to regain comfortable spacing.
Near-contact regressions also cover gaps below the commanded hard clearance,
including the Gazebo formation recorded during the first validation run.
ROS tests cover original and improved
nodes and the stop latch. Experiment tests cover selection, frozen settings, and
historical compatibility. These checks establish implementation behavior, not
biological validation. Calibration against measured trajectories remains future
work; directly opposing pressure can still produce stand-offs.
