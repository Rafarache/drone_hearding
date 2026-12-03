# Distributed search and cow herding

The canonical launch runs cow detection, an independent search/navigation node
for each drone, position controllers, cow movement, and a completion monitor:

```bash
cd ros_ws
source /opt/ros/iron/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build
source install/setup.bash
ros2 launch sjtu_drone_bringup bringup.launch.py
```

The supplied Docker environment uses `/ros2_ws` as the workspace. As before, the
normal launch needs a display for RViz, camera/grid windows, and keyboard
terminals, plus the Gazebo models and YOLO weights used by this repository.

## Configuration

`ros_ws/src/sjtu_drone_bringup/config/simulation.xml` defines the field bounds,
drone and cow starting positions, goal, completion radius, and search footprint.
The launch passes the normal goal radius to navigation and the separate
completion radius to the mission monitor. The default field is
**40 m × 40 m**, centered at the origin (X and Y from -20 to 20 m). At 0.5 m
resolution this uses 6,400 global coverage cells, down from 40,000. Defaults are a goal at
`(-10, -10)`, a **5 m planar completion radius**, a **3 m normal goal radius**, and a conservative rectangular
observation footprint inside a camera sector with a 2–10 m range and 2.09 rad
horizontal field of view.

Each simulation launch places a 0.60 m tall wooden fence on the configured
field edges, low enough for drones to cross at their normal flight height.
Cow controllers steer away from it, and cows must start with enough room to turn
inside it. Drones can fly 4 m beyond the fence on each side. For example, a
20 m × 20 m field from 0 to 20 on both axes allows flight from −4 to 24 on
both axes. Search coverage and tracked cow positions stay inside the fence,
including when a drone observes the field from outside.

The goal settings have distinct purposes:

- `goal_radius_m="3.0"` in `simulation.xml`: cows inside this radius stop
  generating pushing goals; a new arrival triggers the temporary extension.
- `final_goal_reached_radius_m="5.0"` in `simulation.xml`: all cows must be
  inside this radius simultaneously for mission completion.
- `goal_quiet_radius_m` (5.0) in `grid_config.xml`: temporarily expands the
  no-push area for `goal_quiet_duration_seconds` (20 seconds). It must be
  greater than the normal goal radius; it is independent of completion.

All three radii can be changed independently in a Test Lab scenario's
**Field & goal** section and are frozen with each experiment.

To run another starting layout, copy this XML, change the positions, and launch:

```bash
ros2 launch sjtu_drone_bringup bringup.launch.py \
  simulation_config_file:=/absolute/path/to/simulation.xml
```

The observation footprint must fit inside the detector's configured range and
field of view. Viewpoints center each search patch in the modeled camera
footprint. The local navigation solver and visualizations remain configurable in
`grid_visualizer_pkg/config/grid_config.xml`. Individual grid nodes also accept
`show_vector_grid:=false`, `show_occupancy_grid:=false`, and
`show_coverage_map:=false` for display-free tests.

Each drone also opens a **Visited Areas** window showing its independent coverage
over the whole field, with green visited cells, white unvisited cells, and a
coverage percentage, plus red dots for current detected/tracked cows. Labeled
markers show the current drone in blue, peers in purple, and the final goal as
an amber crosshair. Drone labels use their configured indices (D0, D1, etc.),
with the current drone marked as self. It includes
both its own observations and received peer observations, without movement
arrows. Cow dots use the detector topic rather than Gazebo ground truth.
Confirmed cows stay at their last detected global positions while out of view;
looking away and leaving the local map do not erase them. Repeated successful
images that inspect a remembered location without detecting its cow invalidate
that entry after `max_lost_frames` (15 by default). Short detection gaps preserve
memory, and a matching detection resets the miss counter. Absence is checked
inside the conservative processed ground footprint, not the wider association
range. Removed entries disappear from maps and navigation/recovery objectives
on the next updates. The view keeps the field
bounds fixed and remains responsive after the mission stops.

For off-map cows, local arrow/occupancy views show a hollow red edge marker
labeled with the cow's distance. The controller keeps the cow's global position
separate from its clipped local push target (green), recalculating the target as
the drone moves. Clipping never overwrites the remembered cow position.

Set `<show_coverage_map>1</show_coverage_map>` in `grid_config.xml` to enable these
windows by default (use `0` to disable them), then rebuild the package. The boolean
ROS parameter can also toggle an individual drone's window while it is running:

```bash
ros2 param set /simple_drone0/grid0 show_coverage_map false
ros2 param set /simple_drone0/grid0 show_coverage_map true
```

See [cow movement models and literature](ros_ws/src/cow_pkg/README.md) for selectable
Original and Improved local interactions behavior.

## Cow spacing and steering

`cow_pkg/config/cow_config.xml` sets the cow-to-cow repulsion range through
`cow_equilibrium_distance_m`, now **5 m between centers** instead of 4 m.
`cow_repulsion_shape` is reduced from 8 to 3 so repulsion is appreciable before
the 2 m-long cow bodies touch. At 3 m separation, the repulsive magnitude is
0.064 instead of approximately 0.000015. This produces a more spread-out herd;
mission completion uses its separate 5 m radius.

Both forward speed and turning scale with resultant force. `full_speed_force`
is **1.0**, matching the unit peak of the pairwise force curve. For an aligned
cow, speed is `0.5 * min(force_magnitude, 1)` m/s above the stop threshold.
A single neighbor produces full-speed attraction only at **11.75 m** separation;
repulsive speed approaches its maximum as separation approaches zero. Exact
coincident positions retain a zero force vector because their direction is
undefined. Forces from multiple cows and drones add before speed conversion,
so their combined resultant can still reach full speed elsewhere. Resultants at or
below `force_stop_threshold` (0.001) stop both, and `heading_tolerance_rad`
(0.05 rad, about 2.9 degrees) prevents steering corrections for tiny heading
errors. The steering gains are P=1.0 and angular-rate damping=0.2. Damping uses
the cow's measured angular velocity from `/gazebo/model_states`, in rad/s,
instead of yaw changes between messages with an unspecified time interval.
Missing cows and invalid steering inputs receive zero velocity commands.

Rebuild `cow_pkg` and restart the mission to apply these settings. Tests cover
head-on approach with drone pressure and braking lag, bounded steering that
settles near the requested heading, noisy weak forces, measured angular-rate
feedback, and the completion stop latch. The approach test is a controller
simulation; it does not model Gazebo contact forces or guarantee collision-free
motion for every herd layout.

## Drone spacing

Each fellow drone creates a circular obstacle with a **three-cell radius** (1.5 m
at the default 0.5 m resolution), rebuilt from its latest global pose on every
local update. These fixed cells use potential **1.0**, matching cow and map
boundaries. All potential cells remain in **[0, 1]**, including intermediate
relaxation updates. Global search planning
uses the same exclusion radius, and local navigation and recovery avoid the
inflated cells. A drone already inside an exclusion holds until the area clears.
This is a navigation exclusion around the peer's center; it does not enlarge the
Gazebo collision mesh or guarantee an exact physical separation under latency.

Tune `peer_drone_obstacle_radius_cells` in
`grid_visualizer_pkg/config/grid_config.xml`; rebuild the package and restart
the nodes to apply changes. `peer_drone_repulsion_potential` must equal
`boundary_potential`, and configured potentials must stay in [0, 1].

## Independent coverage maps

Each drone's grid node owns a permanent 0.5 m coverage grid spanning the field.
A successfully processed camera image with a matched image-time pose creates an
observation, even if it contains no detections. Observations are sampled at most
1 Hz per camera before updating any coverage map. Set `observation_period_s`
on `<search>` in `simulation.xml` to change the interval (for example, `2.0`
sends at most once every two seconds). The detector's corresponding startup ROS
parameter is `search_observation_period_s`. Frames that cannot be
processed or matched to a pose do not count as searched.

Each message carries just four corners of a box rotated with the camera heading,
instead of the previous 50-point cone outline. The box is inscribed in the
camera sector, so it conservatively leaves some visible ground unmarked rather
than marking unseen ground. Its forward limits are approximately 4–8.14 m and
its width is 11.61 m with the defaults. Both search gain scoring and transmitted
observations use this same shape. Local and receiving drones rasterize the same
box into their independent grids; inference and cow detections keep their own
cadence. This reduces coordinate payload from 3,000 to 48 bytes/second per
camera at the defaults (excluding ROS/DDS headers).

| Topic | Message | Purpose |
| --- | --- | --- |
| `/simple_droneN/processed_view` | `geometry_msgs/PolygonStamped` | Detector's image-time footprint in `map` |
| `/simple_droneN/searched_area` | `geometry_msgs/PolygonStamped` | Drone N's own inspected footprint, broadcast once |
| `/simple_droneN/goto` | `geometry_msgs/Pose` | Current navigation waypoint or explicit hold |
| `/simple_droneN/focusin` | `geometry_msgs/Pose` | Camera/yaw attention target |
| `/simulation/stop` | `std_msgs/Empty` | Permanent mission stop |

The namespace prefix is configurable. Coverage topics are reliable and volatile:
peers rasterize incoming polygons into **their own** grids and never rebroadcast
them. There is no central coverage map, replay, resynchronization, or aging.
A restarted or disconnected drone therefore can have less coverage knowledge.
Navigation waits for its first valid own-camera observation before moving.

Coverage means that an area was inside the modeled camera footprint. It is not
proof that a cow was detected. Static occlusion and obstacle mapping are outside
this implementation; the existing cow, peer-drone, and field exclusions apply.

## Simultaneous objectives

Search ranks fixed, cell-aligned patches up to 2 m square using a distance-only
cost. For each unfinished patch, its camera viewpoint is placed on the line from
the drone toward the patch center, offset by the middle of the modeled camera
footprint (about 6.1 m with the defaults). If already too close, the camera's
minimum viewing distance can require stepping back. Blocked, retired, or
geometrically invalid viewpoints use the nearest valid alternative angle. Every
candidate must fit the entire patch with a 0.5 m margin.

The lowest-cost reachable viewpoint is selected across the whole field:

```text
cost = travel_cells
     + search_wall_weight * min(wall_distance_cells, search_wall_cap_cells)
     + search_peer_weight * sum(max(0, search_peer_radius_cells - peer_distance_cells))
```

Travel is an eight-neighbor shortest-path distance around cow and peer exclusions,
with diagonal corner cutting forbidden. Wall distance is the viewpoint's distance
to the nearest field edge; peer distance is from that viewpoint to each other
drone. All distances are in 0.5 m coverage cells by default. There are no border
bands, startup scoring bias, information-gain score, or exclusive territories.
Observed cells only determine whether a patch is still unfinished.

Tune these values in `grid_config.xml` or the corresponding startup ROS parameters:

| Parameter | Default | Effect |
| --- | --- | --- |
| `search_wall_weight` | 0.2 | Small preference for nearby field borders |
| `search_wall_cap_cells` | 10 | Caps the wall cost at 2 with the default weight |
| `search_peer_weight` | 2.0 | Strength of the nearby-drone penalty |
| `search_peer_radius_cells` | 10 | Peer influence ends at 5 m with 0.5 m cells |

All values must be finite and nonnegative. Zero weight disables that term. These
parameters replace `search_border_first`; rebuild the package and restart its
nodes after editing XML. Positive attraction strength is `1 / (1 + cost)`.
Equal-cost viewpoints prefer the current travel heading, using the initial
separation heading while the startup turn is pending. Each drone retains one
selected viewpoint geometry while that target remains active; a challenger
can replace it under the 20% switching rule. Partial coverage does not move
the retained viewpoint. A viewpoint that
makes no patch-coverage progress in three aligned arrival observations is retired
for 10 simulation seconds. Camera attention follows the active task: its search patch center or its
tracked cow position.

Global search destination selection runs at most once per second by default
(`search_planning_period_s`, a positive startup parameter on each grid node).
The local field still updates at 5 Hz and movement commands at 2 Hz. Cached search
destinations that become blocked, covered, or retired are removed on the next
local update. The whole-map display refreshes at 1 Hz, caches unchanged coverage
cells, and continues drawing the latest remembered cow positions in red. Its
runtime enable/disable boolean still applies immediately on the next UI tick.
Ordinary CMake builds now default to `RelWithDebInfo` for this C++ package;
explicit build types are respected and regression assertions remain enabled.

To profile search separately from Gazebo, from the repository root:

```bash
g++ -std=c++17 -O2 -Iros_ws/src/grid_visualizer_pkg/include \
  ros_ws/src/grid_visualizer_pkg/test/benchmark_search_coverage.cpp -o /tmp/benchmark_search
/tmp/benchmark_search
```

The benchmark now uses the default 40 m × 40 m field. For historical comparison,
on the development machine's 100 m × 100 m scenario, the previous search update
took about 65 ms without optimization (the existing build default), or 13 ms
with `-O2`. The box-based version takes about 6.3 ms with `-O2` and runs at 1 Hz
instead of 5 Hz. Forty camera gain evaluations fell from 2.6 ms to 0.22 ms when
both versions used `-O2`; each heading is now evaluated once instead of twice.
These are isolated CPU timings, not a measurement of full simulation speed.

Search viewpoints and cow push points compete for **one attraction point per
drone**. The default 60% search / 40% cow settings multiply candidate scores;
the winning target receives the full attraction budget. Scores use shared
obstacle-aware travel distances and peer penalties, without normalization
within categories. Search retains its capped wall-distance preference.

Cow scores additionally reward distance outside the active goal radius and
nearby cows that still need herding. Each bonus is capped: goal distance reaches
its full bonus at 20 m, and a distance-weighted count within 5 m reaches its full
bonus at four neighbors. The score is `weight * (1 + goal_bonus + group_bonus) /
(1 + travel_cells + peer_penalty + search_wall_penalty)`. Both bonus weights
default to one. The drone retains its target until a challenger scores more than
20% better, reconsidering challengers once per second. Blocked, unreachable,
covered, or otherwise ineligible targets are replaced immediately. Moving cow
push points follow their associated cow; reaching one does not complete herding.

Objective cells are weighted absorbing cells, with the discrete update
`U = (left + right + up + down) / (4 + lambda)`. Other free cells use Laplace's
equation, while exclusion and field boundaries retain their high fixed values.
The selected objective receives an absorption budget of 32 at 0.5 m resolution,
scaled by cell area. Existing gradient navigation and
geodesic recovery use this field. Invalid/nonconverged fields publish a hold,
replacing stale waypoints. Camera attention follows the subject of the active
navigation task, independently of the direction of translation.

This is a heuristic balance, not a guarantee of complete coverage or finite-time
herding for every layout. Peer crowding reduces duplicate effort without a
central destination allocator. Coverage remains permanent even though cows can
move into previously inspected regions.

## Completion and stopping

`cow_pkg/simulation_completion_monitor` subscribes to `/gazebo/model_states`.
It requires every configured cow, with a unique name and finite position, to be
inside the 5 m completion radius in the **same snapshot**. There is no dwell time or
coverage-completion requirement, and detector tracks are not used for this
decision.

The monitor publishes a reliable, transient-local stop and stays alive so late
subscribers receive it. Cow and drone movement controllers latch it permanently,
clear queued targets, and repeat zero velocity commands. The flight plugin also
rejects subsequent commands, mode changes, and resets; it cancels takeoff/landing
and bypasses command noise. Airborne drones brake through normal physics and
hover, so stopping is not an instantaneous pose freeze. Gazebo and visualization
windows remain open. Restart the mission processes to begin another run.

## Validation

After building and sourcing the workspace:

```bash
ctest --test-dir build/grid_visualizer_pkg --output-on-failure \
  -R 'test_(goal_quiet_zone|search_coverage|stall_recovery|distance_recovery)'
python3 -m pytest -q \
  src/cow_pkg/test/test_completion.py \
  src/cow_pkg/test/test_repeller_forces.py \
  src/cow_pkg/test/test_interaction.py \
  src/cow_pkg/test/test_motion.py \
  src/yolo_pkg/test/test_search_observation.py \
  src/yolo_pkg/test/test_cow_tracker.py \
  src/sjtu_drone_bringup/test/test_search_mission.py \
  src/sjtu_drone_bringup/test/test_gazebo_stop.py
```

Run ROS integration tests in an isolated ROS domain with no active mission.
They cover live coverage exchange, simultaneous objectives, empty cow tracks,
completion edge cases, controller latching, late subscribers, and the real
Gazebo flight plugin during takeoff, landing, and position control. They do not
replace an end-to-end camera/detection mission trial with cows distributed
across the full field.

## Fixed search patches, approach viewpoints, and initial separation

Search uses fixed, cell-aligned patches up to 2 m by 2 m, reduced automatically
for narrower camera footprints with a 0.5 m geometric margin. A new attraction
is chosen from the drone's current approach side, then its viewing position and
direction remain fixed while that patch is retained as the active target.
Partial observations never shift a patch or its selected attraction. Local and peer camera reports remove
completed patches; reaching a viewpoint alone does not count as coverage.
Nearby reachable viewpoints are preferred using the capped wall cost and local
peer penalty described above. Only the selected destination enters the potential field.

A cow-pushing intermediate goal inside or exactly on any cow's 2 m exclusion
radius is omitted. It creates no green goal, attraction, or recovery target;
the node does not relocate it to a nearby free cell. This also applies when its
clipped local grid cell falls within a cow exclusion. Goals are reevaluated on
each local update and return when the blocking cow moves clear.

On startup, drones wait for peer poses and initially turn away from the other
drones' centroid before translating. For two drones these headings are opposite.
Coincident starting positions use deterministic headings spaced by drone index.
The first and subsequent search attractions use the same distance-only cost;
the outward direction breaks equal-cost ties during the initial turn. The nearby
peer penalty discourages duplicate searching without assigning SEARCH/HERD modes
or exclusive territories. Peer penalties also apply to cow target selection.
A single drone skips the initial turn.

Camera attention now follows the **selected navigation task**. While herding,
the drone faces the selected tracked cow, not its intermediate pushing point
behind the cow. While searching, it faces the selected patch center, not the
viewpoint it is flying toward. The inactive search candidate cannot override
cow attention. With no active task, the camera falls back to the eligible local
cow-group center or preserves the current heading if no cows are available.
The initial separation turn still takes priority before normal navigation.

The front camera is mounted rigidly on the drone, without a yaw gimbal. A
`focusin` point therefore controls body yaw through the position controller;
translation toward `goto` is controlled independently, so the drone can move
sideways or backward while looking at its subject. Turning is proportional to
angular error and bounded by the scenario's angular speed limit, so facing a
new subject takes time. These rules select where to look; visibility still
depends on the camera footprint, obstacles, and tracker accuracy.

Both candidate goals appear on drone maps and new web recordings: search uses
a diamond and cow pushing uses a green cross (desktop) or square (web), linked
to its tracked cow in the web map. ACTIVE identifies the one attraction feeding
the field. Candidate markers do not create additional forces. New navigation
telemetry records both goals, the selected task, and camera focus/reason. The
web layer toggle is **Search & cow goals**; older recordings show only the goal
information they actually recorded.

Search and cow score preferences are configured in
`ros_ws/src/grid_visualizer_pkg/config/grid_config.xml` using
`search_attraction_percent` (60) and `cow_attraction_percent` (40). Values must
be nonnegative and total 100; zero disables a category. Configure bonuses with
`cow_goal_bonus_weight`, `cow_goal_bonus_range_m`, `cow_group_bonus_weight`,
`cow_group_radius_m`, and `cow_group_cap`; `target_switch_margin` defaults to 0.2.
Older XML files use the defaults for these additions. Legacy cow potential
priority settings remain readable but no longer rank targets. Rebuild
`grid_visualizer_pkg` and restart the nodes after editing XML. Drone maps show
the single active target and score; switch logs include all score components.
Search telemetry reports a goal only while search is actively selected.

Cow intermediate goals close to the best valid search viewpoint receive an
additional score multiplier. It is 0.05 within 3 m, smoothly rises to 1 between
3 and 5 m using `smoothstep(x) = x*x*(3-2*x)`, and is 1 beyond 5 m. The distance
uses global navigation destinations, not the tracked cow or search patch center.
No feasible, enabled search viewpoint means no penalty. The final calculation is
`adjusted_cow_score = original_cow_score * multiplier`; search scores and all
existing target-selection, switching, camera, and recovery rules stay the same.
A sufficiently high cow score can therefore still win.

Configure `cow_search_penalty_inner_m` (3), `cow_search_penalty_outer_m` (5), and
`cow_search_penalty_max` (0.95) in `grid_config.xml`. The inner distance must be
nonnegative, the outer distance must be larger, and maximum reduction must be
between 0 and 1; all must be finite. A maximum of 0 disables this penalty.
Older configurations use the defaults. The `cow score` diagnostics report the
original score, multiplier, adjusted score, and search separation (`none` when
no feasible search reference exists).

## Distance-field recovery

Relaxation remains the normal controller, with one full-strength attraction. `enable_geodesic_field_fallback=1` enables recovery
when measured motion stalls or oscillates, or when relaxation fails to converge.
The default stall window is 6 simulation seconds and the confinement threshold
is 0.4 m. Larger back-and-forth motion also qualifies when it contains at least
two reversals, at least 0.8 m of travel, and net displacement below 25% of travel.
Motion segments below 0.05 m do not count as reversals. Intentional holds within
0.5 m of a search viewpoint do not trigger recovery. Cow-pushing waypoints are
not terminal holds: the normal field remains active there, and a stalled cow
approach remains eligible for recovery.

Recovery selects one reachable target using obstacle-aware distance plus its
existing attraction-priority cost. It retains the global target while rebuilding
a single-target distance field around moving obstacles and the moving local
window. Search targets retain their patch identity; cow targets use spatial
association within the existing 2 m association radius because the cow topic
contains positions without tracker IDs. Invalid or unreachable targets are
replaced. Zero-strength targets cannot seed recovery. With no safe route, the
drone explicitly holds rather than following a stale waypoint.

`recovery_release_m` now means **minimum approach toward the retained target**
(default 1 m), rather than displacement from the stall position. Returning to
relaxation additionally requires a converged field, normal and recovery headings
within `recovery_alignment_deg` (45 degrees) for `recovery_agreement_s` (3 s),
and at least `recovery_window_progress_m` (0.3 m) of approach in that window.
Target motion beyond one grid cell resets the progress reference. Arrival within
`recovery_arrival_m` (0.5 m) also ends recovery; reaching a clipped intermediate
waypoint does not count as arrival.

After handoff, `recovery_watch_s` (6 s) retains the target. Losing
`recovery_backtrack_m` (1 m) from the best distance, or opposing the recovery
route for `recovery_opposition_s` (1 s), immediately reactivates recovery.
Simulation clock resets, mission stop, and loss of objectives clear recovery
memory. This adds navigation recovery memory, not SEARCH/HERD task modes.

Recovery respects fixed cells, prevents diagonal corner cutting, and caps each
step at the smaller of one grid cell and `max_goto_movement_m`. The vector view
keeps the relaxed field arrows and adds a magenta commanded arrow and retained
target marker, labelled RECOVERY or HANDOFF WATCH. Transition logs identify the
trigger and selected target. Camera attention continues facing the selected
task's cow or search patch during navigation recovery.

Thresholds are in `ros_ws/src/grid_visualizer_pkg/config/grid_config.xml`.
Rebuild `grid_visualizer_pkg` and restart the nodes to apply them. Recovery still
uses a local map and does not guarantee global completeness in every obstacle
layout. The paper's adaptive potential distortion is not implemented.

Standalone checks include a closed-loop saddle fixture using the configured
controller's velocity, acceleration, slowdown, and position tolerance. Run the
live headless recovery check after building and sourcing the workspace, in an
isolated ROS domain:

```bash
ROS_DOMAIN_ID=157 python3 -m pytest -q \
  src/grid_visualizer_pkg/test/test_peer_avoidance_ros.py \
  src/grid_visualizer_pkg/test/test_distance_recovery_ros.py
```

The ROS check covers measured stalls, retained targets, stable-progress handoff,
command bounds, camera priority, simulation-clock resets, and mission stop.
A full Gazebo reproduction of the reported camera/detection scene remains a
separate validation step.

## Experiment batteries and replay

Run `./start_lab.sh` from the repository root and open
**http://127.0.0.1:8765** to create starting layouts, queue repeated simulations,
and replay actual cow/drone trajectories with fading paths. Runs end at success
or at **20 simulated minutes** and save per-entity movement metrics, both clocks,
configuration snapshots and logs locally under `ros_ws/test_results/`. The
detector's remembered cows are available as a separate replay overlay. New tests
also record per-drone searched/unsearched maps and search goals. Replay has layer
toggles, scenario/live-run controls for desktop viewers, and single/bulk
experiment deletion.

The startup script creates or starts the Docker container, builds the image if
missing, installs dependencies, and builds and serves the lab. It reuses a
compatible existing container and an already running server. Docker, Python 3,
Git, and Node.js/npm must be installed on the host. Run `./start_lab.sh --help`
for image, container, port, setup-only, and batch options.

Run `./stop_lab.sh` when finished to shut down the server and container while
keeping saved runs. Both scripts honor `SIM_TEST_CONTAINER`.

See [Herding Lab setup, CLI batches and data format](ros_ws/src/simulation_test_pkg/README.md).
