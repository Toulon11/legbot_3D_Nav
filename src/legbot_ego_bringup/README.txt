EGO paper bringup: native local planning and online PCT task transport

Paper protocol: config/paper_benchmark.json, 1 m/s and PCT 0.2 m.
Includes frozen trial IDs, comparison measurements and EGO runtime parameter audit.
Standalone demo/native tasks continue to use config/native.yaml.
==============================================================

source tools/env.sh
ros2 launch legbot_ego_native ego_exploration.launch.py

This independent entry runs the existing online PCT explorer and its full-path
A*, EGO's own local map, native optimizer and traj_server, plus the GO2 startup
sequencer. Default top speed is 1 m/s, PCT resolution is 0.2 m, native EGO map
resolution remains 0.1 m. The SCAN package retains its historical comparison entry.
Run one complete simulation entry at a time.

The optional task interface adds stamped admission, configured task tolerance,
planner arrival and cancel events around EGO. Its own map, rebound optimization,
B-spline representation and navigation tracking formula are retained. The paper
entry enables body-aware collision queries in the native local map: XY clearance
uses raw hit voxel boundaries and the shared robot_radius + waypoint_safety_margin
(0.40 m), exactly once. Native 0.10 m visualization inflation is not added again.
Native vertical +/- one voxel handling remains independent of XY radius; this
is not a new terrain/ground validator or a full leg collision model.
Rebound/A*, whole-curve final validation and live measured-body checks share
this query. Both optimization stages add a 0.15 m soft clearance preference;
the preference is not a narrow-passage prohibition. Source cloud timestamps are
preserved on raw/inflated map outputs for synchronized diagnosis. Raw cloud
self-return masking precedes inflation; the expanded wall is no longer erased
at the measured body origin. The native
traj_server publishes /ego/native_cmd_vel. ego_task_gateway alone publishes
/cmd_vel: navigation commands pass through without extra speed planning;
completion/cancel gates their output to zero. Observation tasks use a separate
bounded yaw controller, strictly serialized with navigation; they check fresh
native inflated-map data, a conservative full-rotation body envelope, fresh pose,
and a newly received registered sensor frame for each completed view. Repeated
map visualization publications do not count as new sensor evidence. They do not wait for a PCT lock.
Observation completion does not claim target_clear or terrain traversability.

Auxiliary turns and short lateral/reverse recovery share one gateway owner with
navigation. Acquisition and release use the existing GO2 coordinator protocol;
zero output precedes release and completion. Navigation velocities still pass
through unchanged. Auxiliary commands have independent acceleration/jerk limits,
finite-time target braking, and a real unwrapped 360-degree sweep when requested.
There is no positive minimum-speed floor. The optional task-tolerance check runs
in every native FSM state so a short-goal planning refusal cannot hide arrival.
Rotations include bounded position-hold feedback within that same task owner to
limit measured drift. They do not create a second navigation task or cmd source.

ChooseLocalEscape validates a fresh stopped origin and leases one short proposal.
The matching action revalidates the native inflated-voxel segment continuously.
Recovery checks the physical body envelope, deducting the obstacle inflation
already present in the native map. EGO's robot_clearance_* parameters clear
self returns; they are not a footprint inflation model. The gateway reads native
resolution/inflation and robot geometry from their existing configuration files.
An already-colliding native origin is rejected, rather than silently clearing it.
Blocked geometry, stale inputs, missing activation/release, drift and timeout
produce explicit failures. Recovery does not infer ground support or bypass PCT.

The existing scan-named ROS task topics are retained as protocol compatibility
only. No SCAN planner or scan_go2_cmd_adapter runs in the EGO entry. No robot,
policy or RL files are changed. Native task transport defaults off in ego.launch.
Standalone ego.launch defaults to the previous point-collision query; full-curve
validation also applies there, so it is not a byte-identical upstream baseline.

Configuration:
  config/native.yaml: independent native map extents, horizon, limits and topics;
  ego_exploration.launch.py: config/paper_benchmark.json (paper defaults), with optional
  max_vel, max_acc, max_vy, max_yaw_rate and mapping_resolution overrides;
  config/native.yaml gateway section: observation and task timeout parameters.
Observed-obstacle retention (2026-12-10):
  config/native.yaml enables retain_observed_obstacles. Registered cloud hits
  survive missing returns/occlusion; unknown space is not made occupied.
  Clearing uses only finite measured-return rays with an exactly matching
  sensor-origin stamp from /slam/odometry_lidar, not the navigation body pose.
  Missing origins add hits conservatively without free-space clearing.
  lidar_min_range comes from shared robot_geometry.yaml; clearing also respects
  native max_ray_length and stops before the measured endpoint/current hits.
  One miss vote per voxel per scan updates the existing occupancy probabilities;
  current hits win. Inflation is rebuilt from all retained obstacle sources.
  The occupied-address index is pruned only outside the active local window;
  no TTL clears walls, and no dense history-map copy is allocated.
  Low-level ego.launch.py defaults retention off for explicit legacy comparison;
  the paper/native bringup profiles enable it. Protocol v4 records this change.
Original ego.yaml and the fixed 50x50x50 m allocation remain unchanged.
config/native.yaml enables body_aware_collision and preferred_clearance;
standalone ego.launch.py defaults body_aware_collision=false for comparison.
The paper protocol version/audit distinguishes these collision-model changes
from previous runs. Optional PCT reference geometry refinement remains disabled.
If replacement planning fails, only a freshly checked old prefix with sufficient
stopping lookahead and a clear measured-to-reference connector may continue.
Its lookahead includes measured/reference speed, configured acceleration/jerk
and delay allowance. Insufficient safe prefix still invokes emergency stop;
this change does not certify robot braking dynamics or gait stability.

Long return references retain their waypoints. Global polynomial initialization
uses block/sparse linear algebra for the same objective and derivative boundary
conditions, rather than repeated dense inverses. Navigation planning has its own
bounded timeout; execution no-progress timing begins only after a planned spline,
matching mode authorization and fresh native command. Repeated plans do not
refresh motion progress. Navigation execution has no total time limit: measured
progress keeps it active; sustained no-progress releases with zero cmd_vel and
an explicit failure. Exploration retries home no-progress after
mission_execution_retry_delay (default 1 second), retaining the same-position
mission_execution_attempts limit (default 3).

Known limits:
- Original EGO arrival behavior and tracking are preserved; this integration does
  not certify smooth parking or stability at 1 m/s.
- Lateral/reverse recovery requires a clear segment in EGO's native inflated map;
  it does not implement SCAN prediction-overlap exit certificates.
- Physical building runs have exercised repeated navigation and observation;
  full-building completion and stair gait stability remain separate validation.

Local-only manual experiment, no PCT exploration:
  ros2 launch legbot_ego_bringup ego_native_demo.launch.py
Its RViz 2D Goal Pose tool sets XY and uses measured body Z; an external complete
map-frame nav_msgs/Path can be sent to /ego/reference_path. That mode uses native
traj_server directly, with no task arrival or observation extension.

Backend speed isolation and original launch reuse:
- ego_native.launch.py includes the canonical legbot_ego_bringup/launch/ego.launch.py;
  it does not duplicate EGO planner/traj_server startup or change tracking math.
- EGO paper exploration speed arguments default empty and resolve from its
  paper_benchmark.json. Standalone demos resolve from native.yaml; neither reads
  SCAN YAML. The original standalone ego.launch.py defaults remain unchanged.
- Unified exploration accepts ego_max_vel/ego_max_acc/ego_max_vy/ego_max_yaw_rate;
  scan_max_* only affects SCAN. Selected-backend limits also reach the simulation
  GO2 command adapter. max_vy/max_yaw_rate are actuator caps, not new EGO optimizer limits.
- Example: ros2 launch legbot_ego_native ego_exploration.launch.py max_vel:=0.8 max_acc:=0.4

Parallel debugging must isolate both ROS_DOMAIN_ID and GZ_PARTITION, not just
node names. For example, prefix the command with ROS_DOMAIN_ID=216 and
GZ_PARTITION=ego_isolated_debug. Never run both full entries in the same ROS domain.

Unified goal recovery (2026-12-04): exploration delegates a verified safe goal.
The backend first uses its own native local planner, then at most three local
side/reverse exits with native replanning to the original goal after each exit.
The common owner never reads maps, computes splines or publishes cmd_vel.
EGO still uses EGO's own map, optimization and traj_server; the scan_planner
package supplies only shared ROS protocol and the generic task-state executable.
See scan_planner/docs/local_recovery.md and legbot_bringup/config/local_recovery.yaml.

Task position tolerance (2026-12-04):
- exploration's observation_goal_xy_tolerance is the task XY authority for
  navigation, observation, local scan and goal recovery (currently 0.15 m).
- ObservationRequest and ChooseLocalEscape now carry xy_tolerance; recovery
  child actions carry |xy_tolerance=<metres>. Autonomous actions inherit the
  parent task, or exploration's latched /scan/task_xy_tolerance policy.
- No separate observation/recovery XY parameters or 4 cm hold deadband remain.
  An observation inside its task tolerance does not chase a tighter stance.
- Finish, timeout and cancel drain the existing linear and yaw generators to
  zero; publish zero and confirm stop before the serial release handshake.
- Native EGO navigation tracking, maps, optimization and path filtering are
  unchanged by this repair. Collision/sweep and non-XY checks remain active.
- The shared ROS interfaces changed: restart the whole exploration/local
  backend/executor chain together; do not hot-replace a single running node.

Observation yaw response (2026-12-05):
- observation_yaw_response_gain (default 0.5/s; 0 disables) integrates the
  difference between reference and measured yaw rate. The bounded correction
  helps a weak RL response near the target without a fixed minimum speed.
- Existing yaw speed/acceleration/jerk generators, exact-zero capture, safety
  sweep, task XY tolerance and serial stop/release remain in force. Braking
  and direction changes clear the correction; native navigation is unchanged.
- Progress requires a new reduction in remaining target angle. Oscillation
  or rotation away from the target cannot refresh the no-progress watchdog.
- EGO observation logs capture per-view changes and at most one regular sample
  per second: residual angle, reference, correction, command, measured rate,
  braking, fresh-frame availability and time since target-directed progress.

Reference preprocessing policy (2026-12-04):
- Exploration prepares the original PCT polyline before publication: adjacent
  numerical duplicate removal, then obstacle-aware spacing. >20 degree corners
  near the robot envelope plus extra margin restore consecutive original points
  in both directions until the first confirmed open trajectory point.
- GoalRequest.preprocess_reference is forwarded unchanged to EGO TaskRequest.
  Default false bypasses the legacy 0.8m / 20-degree input filter. It does not
  bypass the native reference trajectory builder, local optimizer or collision
  checks, and does not turn intermediate points into stopped navigation goals.
- The existing raw Path input retains its historical preprocessing. To compare
  legacy filtering for exploration tasks, explicitly set exploration YAML
  local_reference_preprocessing: true. Normal default is false.

Reference entry and bounded progress repair (2026-12-04):
- An explicitly prepared multi-point PCT reference uses its first point as the
  geometric global-reference start, matching SCAN's existing convention. EGO no
  longer prepends measured body Z as an artificial millimetre-scale segment.
  All original corners/heights and the exact goal remain. Single point goals
  and legacy raw-Path mode keep their previous handling; local splines always
  start from actual odometry. Native polynomial/local optimizer math unchanged.
- Task-mode EGO returns a concrete local failure after six unsuccessful local
  attempts, rather than cycling emergency/init indefinitely. The
  optional task interface owns this budget; standalone native mode is unchanged.
- execution_progress_timeout (8 wall seconds) uses actual XY/yaw, never spline
  arrivals. Pure rotation cannot extend navigation beyond twice this interval
  without translation. No second goal-position tolerance or speed floor exists.
- Observation/recovery rotations also watch actual angle progress using the
  existing heading tolerance; no angular progress triggers bounded smooth stop
  and an explicit failure. This does not prove the route/observation succeeded.

In-place rotation protection (2026-12-10):
- Turns require a full measured support disk in EGO's uninflated retained map,
  within the current floor's expected ground band. Inflated obstacle absence
  alone cannot authorize a turn. Unknown support and stair drops reject the
  stance using observation_need_safe_stance. No global PCT lock is acquired.
- The shared robot_reference_height is passed from robot_geometry.yaml.
  A bounded, 60-second, 3-metre local cache retains actual ground hits from the
  existing registered ground LiDAR as well as the native sensor. It closes the
  near-body sensor blind area without creating support from empty space; every
  XYZ layer and original height remains separate. No robot/sensor file changes.
  Task XY tolerance stays unchanged; measured outward velocity reserves enough
  displacement for yaw braking. Relative height change and body tilt independently
  reduce yaw speed and trigger a stop. Severe measured instability publishes zero
  immediately. Safety failure cannot wait indefinitely for a quiet measured body.
  After severe instability, new motion stays blocked until actual posture,
  starting height and low speed recover; a final failure is not motion permission.
- Navigation, observation and recovery retain one serial command owner. Robot,
  gait, RL and low-level controller files are not modified.

Trajectory timing (2026-12-12):
- native.yaml enables trajectory_speed_timing. Set it false for a legacy-timing
  comparison; standalone ego.launch.py defaults false. The single-segment
  first/last padding bug is fixed in both modes (double once, never fourfold).
- Reference timing uses distance samples, retains turns and all grade points,
  and checks continuous vector speed/acceleration/jerk bounds through Bezier
  derivative hulls. Failed reference timing retains the legacy reference.
- After native EGO optimization and collision admission, a bounded optional
  retiming trial applies only to flat straight/gentle curves. Its C2 boundary
  triples are exact; speed/acceleration/jerk derivative control hulls, geometric
  deviation and whole-curve body occupancy/clearance must all pass. The accepted
  EGO curve is retained if the trial cannot improve safely or exceeds budget.
- No command multiplication, extra cmd_vel publisher, robot/RL change, increased
  acceleration limit or new arrival tolerance. Retiming/validation compute is
  included in planner refinement timing; source geometry can change slightly
  during fitting and therefore always receives the whole-curve collision gate.
- Reference jerk bounds apply to the reference; final derivative bounds apply
  to adopted cruise candidates. They do not claim all legacy fallback splines
  have gained a new hard jerk guarantee.

Return/stair correction (2026-12-12):
- Optional reference time optimization is restricted to references with <=2cm
  height variation. Multi-height stair/return references use the legacy builder.
- A stopped body already inside ONLY the extra 5cm safety margin can receive
  a short native B-spline exit along its measured forward heading. Exact swept
  segment/voxel distance must keep the 35cm physical radius clear, monotonically
  diminish every existing margin overlap, introduce none, and fully exit at the
  endpoint. Real physical overlap always rejects. No occupied voxel is erased.
- Current map freshness and the actual measured-to-origin corridor are checked
  throughout; no normal replanning is allowed to reset the bounded exit while
  still in the initial margin. Failed/no-progress exit reports failure.
- Exploration delegates blocked return navigation to the backend using a nearby
  PCT-checked point on the existing return reference. Final home remains owned
  by the return mission; exhaustion of the backend's own recovery budget is
  terminal and does not gain another budget via a new parent task ID.
- Final home XY completion uses the task tolerance, not a separate 20cm gate.
