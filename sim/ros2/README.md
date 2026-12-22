# sim/ros2: Isaac Sim scene + ROS 2 bridge

`scene_ros2.py` builds a garage, the XUV700-style underbody (`sim/scene/underbody_geoms.json`) and the `crawler_v5` robot, and publishes sensor data to ROS 2 with ground truth from the simulator.
The base moves from `/cmd_vel` (kinematic, no wheel physics); the arm stays folded.

| Topic | Type | Notes |
|---|---|---|
| `/clock` `/tf` `/joint_states` `/imu/data` | | `/tf` = world to every link (ground truth), 30 Hz |
| `/odom_gt` | Odometry | exact pose |
| `/wheel_odom` | Odometry | dead reckoning with noise (for localisation tests) |
| `/front_camera/image_raw` `/up_camera_front/image_raw` `/up_camera_rear/image_raw` `/head_rgb/image_raw` | Image | 640x480, 5 Hz |
| `/head_rgb/depth` | Image 32FC1 | metres |
| `/head_tof/range` | Image 32FC1, 8x8 | nearest return per zone |
| `/prox_<name>/range` (6: `boom_a_top/left/right`, `elbow_top/left/right`) | Range | VL53L-class single zone, 2 cm to 2 m, 45 deg, 3 mm + 1 % noise, 15 Hz in sim time (about 7 Hz wall). Exact ray vs the car / garage shapes (PhysX scene queries saw no colliders in Isaac Lab 3, so not used) |
| `*/camera_info` | CameraInfo | |
| `/cmd_vel` (subscribed) | Twist | `linear.x`, `angular.z` |

## Run (Singapore L4 VM `l4-train`, see `sim/night/` and `train_model/.env` for the NGC key)
```
export OUT_HOST=$HOME/ros_out GPU_ARGS='-e NVIDIA_VISIBLE_DEVICES=all -e NVIDIA_DRIVER_CAPABILITIES=all'
sim/container/dev_container.sh start
sim/container/dev_container.sh run sim/scene/robot_to_usd.py -e ROBOT=crawler_v5          # once: robot USD with the mass fix
sim/container/dev_container.sh run sim/ros2/scene_ros2.py -e DEMO=1 -e DURATION=120 -e SAVE_EVERY=5 \
   -e ROS_DISTRO=jazzy -e RMW_IMPLEMENTATION=rmw_fastrtps_cpp -e FASTRTPS_DEFAULT_PROFILES_FILE=/output/fastdds_udp.xml \
   -e LD_LIBRARY_PATH=/isaac-sim/exts/isaacsim.ros2.core/jazzy/lib
# a ROS 2 container next to it (copy fastdds_udp.xml to $OUT_HOST first):
docker run -d --name rosx --network host -v $OUT_HOST/fastdds_udp.xml:/fastdds_udp.xml -e FASTRTPS_DEFAULT_PROFILES_FILE=/fastdds_udp.xml -e RMW_IMPLEMENTATION=rmw_fastrtps_cpp ros:jazzy-ros-base sleep 3000
docker exec rosx bash -c 'source /opt/ros/jazzy/setup.bash; ros2 topic list; ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.2}}"'
```
Runs at about 0.6x real time on the L4 with 5 cameras.

## Things that cost time (so nobody repeats them)
- **Docker 29 + `--gpus all`** drops the graphics (Vulkan) libraries, so nothing renders. Use `GPU_ARGS` (see `sim/container/dev_container.sh`) and the `libnvidia-gl-<driver>-server` package on the host.
- **A depth-only camera makes every camera black.** Always request `rgb` together with `distance_to_image_plane` (`render_debug.py` is the bisect script).
- **FastDDS between containers** needs the UDP-only profile `fastdds_udp.xml`, otherwise the topic is listed but no data arrives (shared memory is not shared between the containers).
- Isaac's Python is 3.12, so use the bundled **Jazzy** rclpy (`isaacsim.ros2.core`).

## Localisation test (`localisation/`)
`robot_localization` EKF (`ekf.yaml`: wheel-odom velocities + IMU yaw / yaw rate, `use_sim_time: true`, otherwise it integrates over wall-clock dt and the pose explodes). `eval_loc.py` drives a 58 s, 10 m path over `/cmd_vel` and scores against `/odom_gt` (results in `localisation/results/`).
The sim's wheel odometry has slip built in (3 % short on speed, +0.01 rad/s yaw bias).

| | final position error | RMS position error | final yaw error |
|---|---|---|---|
| wheel odometry | 1.91 m | 0.91 m | 32.1 deg |
| EKF (wheel + IMU) | 0.20 m | 0.12 m | 1.1 deg |

Position still drifts with speed error (nothing gives an absolute position); the next step is visual odometry from the upward cameras.

## Visual odometry (`vo/vo_node.py`) and what it took
Upward camera (`up_camera_front`) -> ORB features -> matches -> 2-D similarity by RANSAC in metric coordinates (per-feature depth from the depth image; in the sim the depth is ground truth, a stand-in for an up-pointing ToF or stereo) -> base twist (camera lever arm removed) on `/vo/odom`, fused by a second EKF (`ekf_vo.yaml`) -> `/odometry/filtered_vo`.
Findings:
- **The folded boom blocked the upward cameras** at y = +-75 mm (they saw the boom, not the car). Moved to y = +-130 mm in `crawler_v5/params.py` and the URDF.
- **A flat-shaded underbody has no features.** The sim now adds about 6600 small boxes (bolts, brackets, ribs) on the downward faces. Real underbodies have this; a clean render does not.
- **LEDs next to the cameras** (`LED_INTENSITY`, default 20000) light the underbody; the garage lights do not reach there.
- **Per-feature depth beats one median depth** (the median jumped 0.07 to 0.19 m between frames).

27 s, 5.3 m drive under the car (one run each, so differences between VO variants are within noise):

| | final pos err | RMS pos err | final yaw err |
|---|---|---|---|
| wheel odometry | 0.66 m | 0.31 m | 14.9 deg |
| EKF wheel + IMU | 0.14 m | 0.10 m | 0.3 deg |
| + VO, per-feature depth, no LED | 0.099 m | 0.069 m | 0.3 deg |
| + VO, per-feature depth, LED | 0.051 m | 0.053 m | 0.3 deg |
| + VO, median depth, no LED | 0.024 m | 0.045 m | 0.4 deg |
| + VO, median depth, LED | 0.145 m | 0.083 m | 0.3 deg |

## 3-D map (`mapping/map_node.py`)
Voxel occupancy map (1 cm) from the upward camera depth (1 % range noise added), built twice during the same drive: with the true camera pose from `/tf` and with the estimated pose from `/odometry/filtered_vo`. At the end of the drive it scores both against the true scene (`/output/scene_shapes.json`, written by the scene): **accuracy** = distance of mapped voxel centres to the nearest true surface; **coverage** = share of true downward faces within 8 cm of the camera path that have a mapped voxel within 2 cm. Output: `mapping/results/` (json + two PLY point clouds).
Result (27 s, 136 depth frames, about 32 700 voxels):

| pose used | median error | 90th percentile | voxels within 2 cm | coverage of faces under the path |
|---|---|---|---|---|
| true pose | 5 mm | 5 mm | 99.98 % | 87.5 % |
| EKF + visual odometry pose | 5 mm | 15 mm | 94.6 % | 86.3 % |
The 5 mm median is the voxel half-size (it is the floor of what 1 cm voxels can show). The pose error costs 5 % of the voxels falling off the surface; the coverage hardly changes.
Limits: ground-truth depth with only 1 % noise (a real stereo / ToF depth is noisier and has holes), only the upward camera, only a short drive, the head depth is not used yet, and it is our own simple map, not nvblox.

## Inspection video (`results_views/inspection_sim.mp4`, 34 s)
Scripted sequence (same table in `scene_ros2.py` `PATH_V` and `localisation/eval_loc.py`): drive 22 s under the car, stop, raise the arm (23-27 s), hold, lower (to 33 s). Panels: side view and up camera / front camera rendered by `VIDEO=1` mode of `scene_ros2.py`; top-right = `mapping/topdown_panel.py` drawn from a separate data run of the same script (`ARM_DEMO=1`, localisation + map + proximity log; data in `mapping/results/video_data/`): car outline, true path (red), estimated path (green), map filling in by first-seen time, six proximity ranges below. The top-down panel and the camera panels come from two runs of the same script, so they agree to a few centimetres, not exactly.
Data run result (22 s, 4.3 m): wheel odometry 0.43 m final error, EKF 0.13 m, EKF + visual odometry 0.05 m; map from the estimated pose: median 5 mm, 90th percentile 15 mm, coverage 85 %.

## Planning grid (`mapping/map_node.py`, `grid_query.py`, `plan_views.py`)
`map_node.py` also builds, from the drive (estimated pose), a **2 cm occupancy + free-space grid** over the strip under the car (rays carved from the camera to each depth hit), computes a **distance-to-nearest-obstacle field** (scipy EDT, floor plane added), saves it as `plan_grid.npz` and scores it against the true scene. `grid_query.py` is the planner-side API (`state`, `clearance`, `is_safe`; unknown = not allowed). `plan_views.py` draws top / side slices and the arm clearance over time. Results in `mapping/results/plan_data/`.
Drive ends mid-car at x about 0.3 m (further on, the spare tyre hangs only 12 cm above the floor); arm raised 17-27 s (scripted, `PATH_V` / `arm_at` in `scene_ros2.py`).

| Measure (drive of 16 s, 3.1 m) | Result |
|---|---|
| Distance error of the grid at known-free cells, median / 90th percentile | 8 mm / 23 mm |
| Grid overestimates distance by more than 2 cm (the unsafe direction) | 3 % |
| Grid underestimates by more than 2 cm (conservative) | 9 % |
| Strip known (free or occupied) | about 1.2 % of the 2.0 m x 2.4 m x 0.6 m grid |
| **Share of arm links inside known-free cells during the raise** | **0 %** |
| Smallest true clearance of an arm link to the car during the raise | 0.1 mm to 4 cm (the sim has no collision: the raised arm touches the underbody) |

Findings: (1) the upward camera maps only a thin strip, so a planner that treats unknown space as blocked would refuse every arm pose: the arm's workspace needs a second map source (head ToF / camera scans, or a pre-scan with the boom raised); (2) the raise used here is not collision free in the car geometry, so the arm planner must check against the map; (3) with unknown cells counted as free the grid would be wrong (it said 2 to 5 cm where the true clearance was about 0).

## Nav2 sweep (`nav/`)
Fixed lawnmower route under the car, driven by Nav2 on top of the estimated pose: 6 lanes at y = -0.45 ... +0.45 m (18 cm apart), x from -1.9 to 0.8 m, 12 waypoints, about 17 m. Nav2 (Jazzy): map_server with a floor-level map of the wheels and spare tyre (`make_floor_map.py`, 2 cm), NavfnPlanner, **Regulated Pure Pursuit** controller (the default DWB cannot turn in place toward the path and the 0.5 m / 10 s progress check fails on lane-end U-turns), static costmap + inflation, 0.60 x 0.38 m footprint. TF: `odom -> base_link` relayed from `/odometry/filtered_vo` (`odom_tf_relay.py`), static `map -> odom` at the start pose (-2.8, 0). The scene publishes ground truth on `/gt_tf` (not `/tf`) so Nav2 owns the TF tree. Waypoints go one at a time (`goToPose`): `NavigateThroughPoses` drops any goal within 0.7 m as "passed", which cut every lane end short in the first runs (and made the first lane-error figure meaningless: with lanes 18 cm apart the distance to the nearest lane can never exceed 9 cm). Scoring: true base y against the lane the segment belongs to (ignoring 0.15 m at each end), true reach, strip coverage of the upward camera. Mac test with a fake kinematic robot: `run_local.sh`. Cloud run: `run_remote.sh` (scene + visual-odometry EKF + Nav2 + sweep; needs ~8 min of wall time for apt).

| | fake robot (perfect odometry) | Isaac Sim, EKF + visual odometry |
|---|---|---|
| Nav2 result | SUCCEEDED, 12/12 | SUCCEEDED, 12/12 |
| Path length / sim time | 17.2 m / 118 s | 17.7 m / 198 s |
| True lane error (rms / p90 / max) | 4.8 / 6.4 / 7.9 cm | **22 / 35 / 37 cm** |
| True reach x / y | -2.8 ... 0.79 / -0.43 ... 0.43 | -2.8 ... 1.23 / -0.43 ... 0.15 |
| Estimate vs truth (rms / max / final) | 0.1 / 0.4 cm | **33 / 71 / 67 cm** |
| Up-camera strip coverage of x -1.9..0.8, y -0.6..0.6 | 57 % | 50 % |
| Samples in blocked floor cells | 0 | 0 (the true path never touched the wheels or tyre footprints, but it ended 25 cm short of the tyre) |

Findings: Nav2 itself works (planning, control, U-turns, 12 waypoints). **The limit is the localisation**: the estimate stays within 1-9 cm for the first 105 s (three lanes), then jumps by 20-25 cm at the lane-end turn near x = 0.8 m (visual odometry logged 49 lost-track events in the run: few inliers while the camera turns in place) and keeps growing to 0.7 m. Nav2 then steers by a wrong pose: the robot believes it is on the outer lanes (y = 0.27-0.45) while the true y stays at -0.4 ... 0.15, and in x it overshoots to 1.23 m. The robot also stood still for about 40 s at waypoint 5 (turn at the lane start) before continuing. Before this, the 3-4 m drives had 5-7 cm error; the sweep has 5 in-place turns, which is the weak case. To do: stop trusting visual odometry translation while turning (use IMU yaw + hold position), a rotation-aware lever arm, and a re-localisation check against the known underbody features; also a collision-aware run (the sim has no collision).

### Fix: no visual-odometry velocity while turning in place
`vo/vo_node.py` now listens to the IMU gyro (`/imu/data`) and stops publishing `/vo/odom` while |yaw rate| > 0.10 rad/s and for 0.4 s afterwards (`TURN_GATE`, `TURN_HOLD`); during a spin the EKF runs on wheel velocity + IMU yaw only. Same sweep, same scene, rerun in Isaac Sim (results in `nav/results/`):

| | before the fix | with the turn gate | fake robot (perfect odometry) |
|---|---|---|---|
| Nav2 result | SUCCEEDED 12/12 | SUCCEEDED 12/12 | SUCCEEDED 12/12 |
| True lane error (rms / p90 / max) | 22 / 35 / 37 cm | **5.1 / 6.5 / 7.4 cm** | 4.8 / 6.4 / 7.9 cm |
| Estimate vs truth (rms / max / final) | 33 / 71 / 67 cm | **7.3 / 15 / 8 cm** | ~0 |
| True reach x / y (m) | -2.8...1.23 / -0.43...0.15 | **-2.75...0.85 / -0.44...0.44** | -2.8...0.79 / -0.43...0.43 |
| Up-camera strip coverage | 50 % | **59 %** | 57 % |
| Sim time / path | 198 s / 17.7 m | 133 s / 17.3 m | 118 s / 17.2 m |

With the gate the true path stays on its lanes (5 cm) and reaches all six of them, and the robot no longer drifts toward the spare tyre. The estimate still drifts 12-15 cm on one lane (seg 7-9, around t = 80-100 s) and recovers; ground-truth depth is used here, so a real ToF will be worse. One run per variant, so differences of a few cm are within noise. Not yet tested: a gate threshold sweep, a turn done as an arc, collisions (the sim has none), real ToF noise.

## Arm motion planning (`arm/`, MoveIt 2 Jazzy, runs in Docker on a Mac, no simulator needed)
Config generated from the URDF (`make_moveit_config.py` -> `arm/config`): group `arm` = yaw, shoulder, pitch, telescope_1, head_tilt (**5 joints**: `telescope_2_joint` mimics `telescope_1_joint` in the URDF, so both stages extend together), named states `travel` (all zero: arm folded flat, the up cameras see the underbody) and `ready` (shoulder 0.5, pitch 0.3, telescope 0.08 - the sim's scripted raise). Self-collision on, except pairs that touch by design (nested telescope stages, probe in head: `extra_disabled.json`). OMPL RRTConnect, planning only, frame `base_link` (the world is expressed in the robot frame at each stop). `arm_kin.py` = numpy FK / IK / clearance from the URDF; `arm_world.py` = car + floor shapes from `sim/scene/underbody_geoms.json`, voxel maps -> boxes, 8x8 ToF emulation; `run_arm_tests.py` = the experiment. Run: `docker build -f Dockerfile.moveit -t moveit-local .`, then `run_move_group.sh` in the container and `run_arm_tests.py OUT.json -1.8 -0.9 0.0`.

Geometry that matters: the lowest underbody parts are the fuel tank bottom (0.18 m above the floor) and the transmission pan (0.19 m); the floor pan is at 0.30 m; base_link is 0.06 m above the floor. **The sim's `ready` posture puts the head 0.39 m above the floor, i.e. through the underbody** (the sim has no collision, so it never showed).

Experiment: 3 stops (base x = -1.8, -0.9, 0.0 m), 10 targets each = points on downward faces of the underbody (bottom 0.22-0.31 m, not hidden by another part), goal = head 8 cm below the face, camera axis within 32 degrees of vertical (IK, up to 40 random starts). Plan travel -> goal with OMPL against four versions of the world, then check every plan against the TRUE shapes (arm link centre lines minus link radius, 3 cm joint steps; a plan counts as colliding if any sample has negative clearance):

| world the planner sees | goals valid / 20 reachable | plans found | plans that collide in truth | median true clearance of plans |
|---|---|---|---|---|
| A  truth (all shapes) | 14 | 14 | **0** | +23 mm |
| B  up-camera map from the sweep (strip only), unknown = free | 18 | 16 | **10 (62 %)** | -33 mm |
| C  head-ToF pre-scan, unknown = free | 16 | 16 | **13 (81 %)** | -67 mm |
| D  head-ToF pre-scan, unknown = blocked | **0** | 0 | - | - |

Of 30 targets, 20 (67 %) have an IK solution at all (a 5-joint arm: the plane through the turntable, one position and the camera pitch); with a perfect map 14 (47 %) can be reached collision-free. Planning is fast (median 30-45 ms per plan).

The scripted pre-scan (224 head poses: yaw -0.9...0.9, shoulder 0.1-0.45, pitch 0/0.2, telescope 0/0.1, tilt 0/0.8; a pose with true clearance < 2 cm is skipped, standing for the boom / elbow proximity sensors) could use only 28-58 of 224 poses (166-196 unsafe) and saw 6-16 % of the 1.4 x 1.2 x 0.5 m workspace as free (83-93 % unknown). 8x8 ToF, 45 degrees, 1 m range, 3 % noise, 2.5 cm voxels. **Findings:** (1) with a perfect map the arm can plan collision-free to 47 % of the underbody targets, and the planner is not the bottleneck; (2) the up-camera map alone is not enough: 62 % of the plans go through the real underbody; (3) a sparse ToF scan with unknown = free is worse (81 %), because 8x8 returns hit a surface at a few points and the arm slips between them; (4) a conservative planner (unknown = blocked) finds nothing: the goals sit in space the pre-scan never saw. So the arm needs **incremental scan-and-plan** (plan a short move into seen-free space, scan, repeat), not a one-shot pre-scan; this is not built. Not tested: that loop, the real head ToF pose / boresight (assumed +x of head_link), real ToF noise and dropouts, collision of the arm with the car in Isaac (the sim has no collision), more than one target set / seed, MoveIt Cartesian paths, cuMotion.

## Autonomous mapping, exploration and sweep (`auto/`) - no hand-made map, no hand-written lanes
The robot builds its own map from its sensors and its own pose estimate (EKF + visual odometry), explores, plans lanes from that map and sweeps them with Nav2. The ground truth is only used afterwards, for scoring (`eval_run.py`, `eval_map.py`).
- **Sensors** (`sensors.py`, VL53L5CX-class 8x8 ToF, 45 deg, 1 m range, 3 % noise): `front_tof` + `front_left_tof` + `front_right_tof` on the top edge of the front plate (centre and +-40 deg), `up_tof_front` / `up_tof_rear` pointing up (as the cameras: x 0.25, y 0.13 and the mirror).
- **Mapper** (`mapper_node.py`): 5 cm cells x 8 vertical layers of 2 cm (floor to 0.16 m; the robot is 0.135 m tall). A ray marks every layer it crosses free (the whole ToF cone, sideways and vertically) and the layer of its return occupied; floor returns are ignored. **A cell is passable only if every layer of the robot's height has been seen free**, blocked if any layer is occupied, else unknown. Upward ToF: ceiling below the layers = occupied (a low underbody part). Output `/map` (OccupancyGrid) + `/ceiling_cm`.
- **Mission** (`mission.py`): look-around turn at the start (assumption: the operator parks the robot on clear floor; Nav2's own spin refuses because unknown space counts as collision) -> drive forward until an underbody is overhead -> **explore**: goals on the edge of the zone where a low ceiling was seen (within 0.45 m of it; the car outline ends the zone because open floor returns no ceiling), reachable through cells where the 0.60 x 0.38 m body (+4-5 cm) fits, spin scan only where a full 0.39 m disc is known free -> **plan lanes** (0.2 m apart along x) over cells where the body fits, lane ends where the disc fits -> sweep with Nav2 (live `/map`, planner clearance 0.22 m, Regulated Pure Pursuit, controller collision check off because with a polygon footprint Nav2 wants 0.44 m between centre line and obstacle; the footprint-aware feasibility is done by the mission).
- **Scoring against the truth** (never seen by the robot): true footprint (7 x 5 points, heights 2-13 cm) against every underbody shape per pose = the collision check the sim itself does not have; body-swept share of the cells that are traversable in truth; map vs truth.
- Local development: `world_sim.py` is an analytic stand-in for Isaac Sim (kinematic robot, same topics, ToF ray-cast against the true shapes, estimate drift of ~0.4 % of path); `run_local_auto.sh` runs it all in the `nav2-local` Docker image.

Result (stand-in world, one run, drift model on): 80 explore goals, **17 lanes planned by the robot from its own map, 17 / 17 driven**, 59.8 m, 1338 s sim; **2 of 2287 pose samples in collision (0.09 %, a wheel bulge by a few mm: `wheel_rear_R`)**; **83 % of the underbody area that is traversable in truth was swept by the body, 74 % seen by an upward ToF**; map: 97.6 % of the area under and around the car known, no cell marked blocked that is free in truth, 5.6 % of the "free" cells blocked in truth (almost all within 5 cm of an obstacle); estimate vs truth 3.0 cm rms.

What it took (each step was a measured failure, results in `auto/results/` are the last run):
1. Hand-typed floor map: the real hazards are only the 4 wheels and the spare tyre (everything else hangs at 18 cm or higher, the robot is 13.5 cm tall), so the old hand map happened to be right; but the old sweep never checked it.
2. Centre-distance clearance clipped tyres: the nose is 0.30 m ahead of the centre and a spin sweeps 0.36 m; first autonomous runs collided in 20 % of samples, 10 % after bigger clearances.
3. A single ToF ray proves free space only at its own height: rays at 9 cm pass under the spare tyre's underside (12 cm) that the robot top (13.5 cm) would hit; fixed by the layered map (collisions 4 % -> 0).
4. One forward ToF sees a 0.5 m wide corridor, so the body (0.50 m with margin) barely fits in what it knows and exploration stops after 3 m: **three forward ToFs (centre and +-40 deg) take coverage from 15-30 % to 83 %**.

Not done / caveats: not run in Isaac Sim yet (the scene does not publish the five ToF topics; the stand-in world uses the true shapes with ToF noise and range only, no multipath, dropouts or shiny-surface effects); the tilted side ToFs and the top-front mounting are assumptions about hardware (6 ToF in total with the head one: 3 front, 2 up, 1 head; 3 are bought); one run per configuration (results vary run to run: two earlier runs ended after 10 s because of an empty frontier); exploration hit its 80-goal cap; the underbody outline is not detected, only implied by the ceiling; spare tyre and wheels are never entered (correct: the robot cannot fit under the tyre); depth noise 3 %.
