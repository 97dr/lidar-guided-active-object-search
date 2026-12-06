# Residential object search

## Problem and scope

The robot will search for a designated object in a furnished residence. The research focus is 2D LiDAR-guided viewpoint selection, Bayesian target belief updates, and search efficiency. The residential world provides realistic geometry for evaluation. Future RGB-D sensing will supply object observations.

Phase 1 supplied an offline residential simulation for manual driving and LiDAR inspection. Phase 2 adds RGB-D observations to the residential rover. The original arena, active-search launch, classroom demo, detector, belief update, and viewpoint policy are preserved. Phase 3 adds an independent RGB-D target observer. Autonomous residential search and coupling observations to the belief and viewpoint policy remain future work.

## Phase 1 environment and constraints

- The interior footprint is **7.60 × 6.40 m**, matching the baseline belief grid dimensions. Low cutaway walls expose the living, kitchen, and dining areas in Gazebo. Two interior partitions leave a 3.68 m central opening. The compact side gaps between furniture are part of the scene geometry.
- The sofa, coffee table, kitchen counter, dining table, four chairs and TV stand use original, locally authored SDFormat primitives in [residential.sdf](src/perception_sim/worlds/residential.sdf). A search for Fuel furniture did not yield a practical ready-to-use set. There are no imported assets or third-party asset licenses. The furniture is part of the existing `perception_sim` package, whose manifest declares `UNLICENSED`. No meshes, textures or network downloads are needed at launch.
- Named visuals and compound box colliders preserve actual legs, supports and overhangs. The sofa has 0.14 m of space beneath the seat frame. The coffee tabletop underside is 0.36 m above the floor, the chair seat undersides are 0.41 m, and the dining table apron starts at 0.62 m. Each piece retains its own support colliders. The rug and tile are visual floor finishes on a flat slab.
- Phase 1 embedded an exact copy of the arena rover. Its 360-ray, 10 Hz GPU LiDAR has a nominal plane 0.30 m above the floor and keeps the arena's 0.01 m Gaussian range noise. ROS uses the same `/scan`, `/odom`, `/cmd_vel`, `/clock`, and TF interfaces, with `odom → base_link → lidar_link`. Furniture is static and the scene uses simple materials for WSL2 software rendering.

## Phase 1 verification and limitations

- Built both packages with `colcon build --symlink-install --packages-select perception_sim active_lidar_search`. SDFormat validation returned `Valid.` and all six existing search regression tests passed. The residential and baseline rover XML matched exactly.
- Gazebo Harmonic 8.15 and RViz opened simultaneously under WSLg using llvmpipe. The existing `ros2 run perception_sim check_sim.py` passed in that graphical session. It verified fresh 360-ray scans, an odometry displacement greater than 0.25 m, a forward range decrease greater than 0.12 m, and a stop.
- In a separate headless run, both scan and odometry timestamps advanced. Comparing one stationary scan with the 0.30 m slice of the SDF visuals put 344 of 360 rays within 0.06 m of the predicted first surface, with median absolute error 0.009 m. Matches included the walls, sofa, counter, TV stand, and legs of the coffee table, dining table and all four chairs. This was a single-pose geometry check.
- The scan passes below tabletops and chair seats and above the sofa feet, TV stand feet and counter toe kick. Those low colliders lie within the rover wheel or body height and can make contact if the rover reaches them. In this layout they are recessed behind visible furniture bodies. The above-plane furniture has nominal vertical clearance over the level rover. Slender legs can still fall between rays, and a pitched rover changes the scan and clearance geometry. Verification covered the forward motion check and static geometry inspection. Full-route collision testing and rendering throughput benchmarks remain open.

## Phase 2 RGB-D integration

The residential rover has one native Gazebo Harmonic RGB-D sensor. The optical center is 0.18 m forward and 0.26 m above `base_link`, about 0.40 m above the floor at spawn. The camera points forward and 10° down to include nearby floor and furniture legs. The horizontal field of view is 70°, with a 0.15–6.0 m clip range. Both channels use 320 × 240 at a configured 10 Hz. This trades small-object detail and long-range coverage for lower rendering, transport and visualization load under llvmpipe. The mount is virtual and adds no mass or collision geometry.

| ROS topic | Message and encoding | Frame |
| --- | --- | --- |
| `/rgbd/image` | `sensor_msgs/msg/Image`, `rgb8` | `rgbd_optical_frame` |
| `/rgbd/depth_image` | `sensor_msgs/msg/Image`, `32FC1`, optical-axis depth in metres | `rgbd_optical_frame` |
| `/rgbd/camera_info` | `sensor_msgs/msg/CameraInfo`, shared pinhole calibration | `rgbd_optical_frame` |
| `/rgbd/points` | `sensor_msgs/msg/PointCloud2`, organized XYZ and packed RGB | `rgbd_link` |

The camera TF chain extends `odom → base_link → rgbd_link → rgbd_optical_frame`. The optical axes point right, down and forward. The native cloud's measured axes point forward, left and up, so the bridge publishes it in `rgbd_link`. The RGB-D bridge uses lazy best-effort subscriptions. RViz shows the LiDAR, RGB, depth, cloud and TF. Disable **RGB-D cloud** in RViz if software rendering or cloud transport limits responsiveness.

### Phase 2 verification

- Both packages built, SDFormat validation passed, and all six existing search regression tests passed. Comparing the residential SDF with its Phase 1 version after removing the RGB-D sensor produced identical geometry and rover configuration.
- Gazebo and RViz launched under WSLg with llvmpipe. All four camera messages arrived with the expected encodings, 320 × 240 dimensions, frames, and common simulation timestamps for matched captures. The reported intrinsics were `fx = fy ≈ 228.50 px`, `cx = 160`, `cy = 120`. Static TF and the composed odom-to-optical transform resolved.
- At spawn and in translated and rotated views, valid cloud pixels matched RGB byte for byte and their optical Z matched depth exactly in the sampled frames. Reprojection was about 0.71 px from integer pixel indices, consistent with a half-pixel offset on each axis. From spawn, 59,892 of 62,683 comparable depth pixels were within 0.04 m of the first surfaces from an offline ray cast against known SDF geometry. Median absolute error was 0.0034 m. The depth image resolved chair and table-leg surfaces below the LiDAR plane, as well as seats and tabletops above it. This check does not establish visibility of recessed feet or coverage outside the forward FOV.
- The rover translated about 0.36 m, turned 0.67–0.70 rad, and stopped. In a timestamp check against nonzero odometry velocity, RGB, depth and calibration shared 16 capture times during translation and 13 during rotation. LiDAR and odometry continued publishing.
- Across two short graphical runs with all displays enabled, arrival rates were 8.7–9.5 Hz RGB and depth, 8.7–9.4 Hz calibration, 1.7–3.6 Hz cloud, 8.8–9.6 Hz LiDAR and 26.1–28.4 Hz odometry, with a simulation real-time factor of about 0.88–0.96. Best-effort cloud delivery lagged and missed some captures. Use capture timestamps to pair RGB and depth and treat cloud rate as host- and load-dependent. These checks validate simulated sensor observations, with no 3D target localization implemented.

## Phase 3 remote observation

`residential_observation.launch.py` creates a temporary copy of the Phase 2 world with an original 188 × 52 × 22 mm remote. It has a case collider, faceplate, keypad, navigation pad, power key, and optional magenta/cyan markers on the top and sides. It supports `target:=floor`, `table`, `behind`, `under_sofa`, `none`, or a custom `x,y,z,yaw_deg` pose. Coordinates refer to the case bottom, in metres, with yaw about world +Z. `target_yaw` can override the preset yaw. Choose a valid support height and clear volume when supplying a custom pose. The scenario generator alone consumes placement arguments. The observer has no Gazebo pose interface.

The observer exact-synchronizes RGB, depth and CameraInfo by simulation timestamp. Its replaceable RGB backend returns a bounding box, a heuristic confidence score, and an optional pixel mask. The current backend requires neighboring magenta and cyan pixels. Localization uses valid depth inside the mask, rejects depth outliers around the median, back-projects using pixel centers and camera intrinsics, and transforms the estimated visible marker surface point into `odom` at capture time. PointCloud2 is unnecessary and is disabled by default in the Phase 3 RViz preset.

- `/target/status` (`std_msgs/msg/String`, JSON) carries the capture stamp, confidence, detector latency and status. `negative` means a valid aligned observation with no marker. `invalid_data` covers invalid input, insufficient target depth, or unavailable capture-time TF. `missing_data` means no synchronized input for one wall-clock second. Only `detected` supplies a 3D observation.
- `/target/position` publishes a capture-stamped `PointStamped` in `odom`. `/target/marker` displays the estimate and clears on negative or unavailable observations. `/target/annotated` publishes the RGB overlay on demand.

### Detector selection and measured results

Evaluated the official [Megvii YOLOX-Nano 0.1.1rc0 COCO ONNX checkpoint](https://github.com/Megvii-BaseDetection/YOLOX/releases/tag/0.1.1rc0) using OpenCV 4.6 DNN, 416 × 416 letterboxing and two CPU threads on an Intel Core i9-14900HX. The [upstream source license](https://github.com/Megvii-BaseDetection/YOLOX/blob/main/LICENSE) is Apache-2.0. The checkpoint was downloaded for local evaluation only (SHA-256 `c789161ed43c8269fcd4e67c67eeeb4e80c622da2eb296a20bc6007bd18a0b7d`). The release does not provide a separate checkpoint license, and no weights are redistributed. The unmarked remote yielded **0/80** remote detections at confidence 0.25 across three visible floor poses and one partial-occlusion pose, and **0/60** alarms across full occlusion, no target and distractor scenes. The highest candidate remote score in any target-visible scene was 0.00072. Per-scene median CPU inference was 81–96 ms. The deployed paired-color detector uses the existing OpenCV/NumPy stack and adds no model files or GPU dependency.

| Marked scenario | Detections / frames | Median confidence | Median / max 3D error |
| --- | ---: | ---: | ---: |
| Floor at 0.92 m, yaw 90° | 20/20 | 0.984 | 2.73 / 2.73 cm |
| Floor at 1.22 m, yaw 35° | 20/20 | 1.000 | 1.19 / 1.19 cm |
| Floor at 1.72 m, yaw 110° | 20/20 | 0.914 | 2.44 / 2.44 cm |
| Partially occluded at 1.12 m, yaw 90° | 20/20 | 0.990 | 2.72 / 2.72 cm |
| Moving toward the remote, starting at 1.25 m | 20/20 | 0.956 | 2.77 / 2.93 cm |
| Coffee table, east approach from 1.05 m | 20/20 | 0.900 | 0.69 / 0.70 cm |
| Fully occluded, absent, separated single-color distractors | 0/60 | — | — |

Distances refer to the initial rover-base and remote poses. Each row used 20 capture timestamps per condition, including 20 each for the three final negative controls. Floor tests used the normal spawn, and the table trial used a spawn facing the table. Ground truth was the known Gazebo marker surface transformed into the initial odom frame by the evaluator. The robot drove about 0.285 m and stopped in the motion trial. Per-condition median marker inference was 1.46–3.45 ms, with p95 up to 14.28 ms. These are repeated frames from a small controlled scene set. The GUI launch also delivered annotated images and recovered from a paused stream and an injected invalid depth encoding. The remote model and all five generated preset worlds passed SDFormat validation, both packages built, and nine tests passed (six baseline, three Phase 3).

Similar adjacent colors can spoof the marker. The score describes color support and balance and is uncalibrated. Small, partially visible or grazing-angle markers can fail as pixel support drops. The behind-furniture and under-sofa presets are available for inspection, with no visibility or detection guarantee. The estimate is a marker surface point in wheel odometry, so it is affected by marker extent and odometry drift. Phase 3 does not trigger navigation.

## Phase 3.5 textured apartment

The enhanced launch selects a separate 7.60 × 6.40 m apartment and reuses the Phase 3 RGB-D observer. The Phase 3 world and presets stay available. A source snapshot is in backups/phase3-source-20261203T042315Z.tar.gz (private archive: `backups/phase3-source-20261203T042315Z.tar.gz`), with SHA-256 `4f1c4d9756eaf79f7aa7d52f92edcbaf7a0540f43a0a4b96835fac8a5232d797`. To inspect the backup, extract it into a separate directory with `tar -xzf backups/phase3-source-20261203T042315Z.tar.gz -C /path/to/existing/restore-directory`.

### Design and assets

- The [enhanced world](src/perception_sim/worlds/enhanced_residential.sdf) keeps the living, kitchen and dining zones around a central passage. It uses opaque 2.20 m back walls and lower near walls for the three-quarter view. The kitchen has a sink and fitted cabinets, refrigerator, breakfast bar and tiled floor. The living room uses timber flooring, a sectional, a pedestal table, rug, TV and console. A dining table and four chairs create gaps at leg height.
- Eleven unique local textured COLLADA assets come from the MIT-licensed [AWS RoboMaker Small House World](https://github.com/aws-robotics/aws-robomaker-small-house-world/tree/ros1/models). [Asset inventory and license](src/perception_sim/models/apartment_assets/SOURCES.md) records the exact upstream names and texture resizing. Harmonic loads the DAE visuals and PNGs from the package resource path. Only the selected visuals and their textures ship, roughly 12 MB on disk. The scene uses static furniture, a simple indoor light setup, and disables shadows and the external grid.
- Physics uses separate boxes around furniture supports and structural components. The sectional keeps under-seat gaps between feet and braces, the coffee table retains a narrow pedestal and the dining set retains individually collidable legs. Conservative bounds on rounded or tapered components can make physics slightly wider than the visible surfaces. Some feet or braces are below the LiDAR plane, while the camera can see nearer portions of those surfaces. The [5 cm static map](src/perception_sim/maps/enhanced_residential.yaml) projects collisions from floor level to 0.32 m in the Gazebo world frame. It omits floor finishes and the target, includes no robot inflation, and is available for offline planning experiments.
- The default camera fits the entire model into approximately 83% of viewport height. [Gazebo screenshot](docs/phase35-gazebo.jpg) and [RViz screenshot](docs/phase35-rviz.jpg) show the final presentation. RViz puts annotated RGB and depth beside the LiDAR view, with a cyan rover heading and an enlarged magenta 3D estimate. A dark image banner distinguishes detection, negative, invalid and missing observations. Raw RGB, TF and point cloud remain available as optional displays. The same sensor geometry, synchronization, marker detector, localization and search policy are used. The Phase 3 observer changes are gated behind its presentation parameter.

### Verification and remaining limits

Both packages built. The original arena passed the baseline motion smoke test and the original Phase 3 launch localized its floor remote in 30/30 observations. The enhanced world and all five generated target configurations passed SDFormat validation, and all nine existing tests passed. The layout audit checked all texture references, the rover XML apart from chassis color, support and collision clearance for every target preset, and a nominal minimum **0.458 m** clearance from the robot center along the tested kitchen route. The behind preset lies inside the initial camera FOV and the refrigerator intersects the sightline to the marker. A deeper under-sofa trial yielded only negative observations. Moving the remote just inside the seat edge and using the closer side view exposed both marker colors.

| Scenario and starting view | Observations in the sample | Localized positions |
| --- | ---: | ---: |
| Floor, default (10 s graphical run) | 90 detected | 90 |
| Table, table view (5 s headless) | 49 detected | 49 |
| Behind refrigerator, default (5 s headless) | 50 negative | 0 |
| None, default (5 s headless) | 50 negative | 0 |
| Under the sofa near its edge, sofa view (5 s headless) | 49 detected | 49 |

The WSLg llvmpipe floor trial delivered **10.0 Hz RGB, 9.2 Hz depth, 9.9 Hz LiDAR, and 29.2 Hz odometry** over 10 s at **0.993 real-time factor**. A second graphical sample gave 0.996 RTF and 9.3 Hz depth. RViz showed 31 fps in the captured frame with the cloud disabled. FPS is a snapshot; sustained UI latency was not benchmarked. Live checks validated finite 360-ray scans, TF to the camera and LiDAR, RGB/depth encodings and camera intrinsics, and 91 matched RGB/depth/calibration timestamps in the final graphical sample. Against spawn collision geometry, 317/360 LiDAR rays and 717/768 sampled RGB-D rays were within 6 cm, with median absolute differences of 11 mm and 2 mm respectively. Mesh contours, box bounds, thin legs and visual-only trim can yield larger errors at some bearings. This was a static first-return comparison, not a collision guarantee.

The rover translated, turned and stopped on command. In the default-spawn combined trial, final wheel odometry was `(2.147, 1.751, 1.532 rad)` while the Gazebo pose was `(1.759, 1.338, 2.057 rad)`. The cause of the discrepancy was not isolated. In a separate aisle-aligned run the rover traveled **1.75 m** through the gap between the breakfast bar and refrigerator, stopped, and its Gazebo endpoint was `(2.150, 1.669, 1.571 rad)`. Autonomous navigation and full layout collision coverage remain unverified. One RViz instance emitted a glibc assertion during shutdown after the measurement and screenshot, and another shut down normally.

### Commands and files

With the workspace built and sourced:

```bash
export ROS_DOMAIN_ID=79 GZ_PARTITION=residential_phase35
LIBGL_ALWAYS_SOFTWARE=1 GALLIUM_DRIVER=llvmpipe QT_QPA_PLATFORM=xcb \
  ros2 launch perception_sim enhanced_residential_observation.launch.py target:=floor
```

Use `target:=table start:=table_view` for the coffee table, `target:=behind` for the initial occlusion, `target:=under_sofa start:=sofa_view` for the sectional, or `target:=none` for the negative control. Omit the start override to keep the common spawn. The custom placement `target:=2.18,-1.34,0,90` puts the remote in the dining area between chairs. Use Gazebo scroll and orbit controls for close-up inspection. To use the original environment, run `ros2 launch perception_sim residential_observation.launch.py target:=floor` with the same rendering settings and its own domain and Gazebo partition if running concurrently.

Phase 3.5 adds `worlds/enhanced_residential.sdf`, `models/apartment_assets/`, `maps/enhanced_residential.{pgm,yaml}`, `launch/enhanced_residential_observation.launch.py`, and `config/enhanced_residential.{config,rviz}` in `perception_sim`. Shared changes in `residential.launch.py`, `residential_target.py`, `target_observer`, and `CMakeLists.txt` provide optional GUI selection, scenario presets, opt-in presentation overlays and map installation. The validation record (private archive: `docs/phase35-validation.txt`) contains the sampled runtime results. The repeatable checks are [audit_enhanced_layout.py](src/perception_sim/test/audit_enhanced_layout.py) and [check_enhanced_sim.py](src/perception_sim/test/check_enhanced_sim.py). Run the latter in a sourced second terminal using the same ROS domain, for example `python3 src/perception_sim/test/check_enhanced_sim.py detected --seconds 10 --compare-spawn-geometry`.

## Phase 4A localization and navigation

The separate residential navigation launch reuses the enhanced apartment, rover, bridges, and RGB-D observer. It adds a map-frame localization and navigation node. Manual goals are supported. Target identity, target detections and Gazebo ground truth are absent from navigation inputs. The original active LiDAR search implementation, Bayesian belief, and NBV policy remain as documented above. The pre-change snapshot is phase35-source-20261203T044642Z.tar.gz (private archive: `backups/phase35-source-20261203T044642Z.tar.gz`), SHA-256 `0885ee36d6878ca199df513fed411629ad128decfa09553d3cff29228993b7ff`. Extract to a separate directory for source recovery.

### Audit and diagnosis

- The rover has 0.10 m radius, 0.05 m wide cylinder wheels with centers at `y = ±0.21 m`, 0.04 m below the chassis origin. Both revolute axes are model +Y. The wheel links have a +90° roll, aligning the cylinder axes laterally. Wheel masses are 0.6 kg each with principal inertias `(0.001625, 0.001625, 0.003)` kg·m². The 5 kg chassis has its center of mass 0.07 m aft of the origin, with inertias `(0.06, 0.12, 0.17)` kg·m². Wheel contacts have no explicit friction override. The rear ball is a fixed chassis collision with ODE `mu = mu2 = 0.01`; it has no caster joint. The 2 ms physics step and the DiffDrive radius, track and ±0.6 m/s² linear acceleration settings are unchanged. [Enhanced SDF](src/perception_sim/worlds/enhanced_residential.sdf).
- Harmonic DiffDrive integrates measured joint positions into its spawn-relative planar `odom`, published at 30 Hz along with `odom → base_link`. `/clock`, odometry and the 10 Hz scan carry simulation timestamps. Static publishers retain `base_link → lidar_link` and the RGB-D mount/optical frames. The navigation node is the sole new `map → odom` publisher. Its planar map XY and yaw are aligned to the apartment world through the configured spawn and a scan match; vertical offsets follow the existing odom convention. The observer still publishes its 3D estimate in `odom`. [Harmonic DiffDrive source](https://github.com/gazebosim/gz-sim/blob/gz-sim8/src/systems/diff_drive/DiffDrive.cc).
- The original `SearchNode.navigate()` drives straight to short viewpoint goals with a local scan probe and stale-data stop. `Scan.route_clear()` checks a swept segment and `Belief.select()` scores clearance-filtered local proposals using belief-weighted detection probability minus distance and turn cost. These interfaces and their original behavior were preserved. Phase 4A adds obstacle-detouring routes, a map frame and explicit terminal status.

The original Phase 3.5 sequence reproduced **0.567 m** of position difference and about **30.2°** of yaw difference after its second translation. Reproduction log (private archive: `docs/phase4a-phase35-reproduction.txt`). The controlled evaluator brackets ROS and Gazebo poses at common simulation timestamps and compares relative SE(2) displacements in each source's initial heading. This removes world/spawn origin and initial-yaw mismatches. At rest and in ±0.56 m straight tests, divergence was negligible. The reported 90° turn was physically 101.89°, and the commanded negative 180° turn was physically about −204.11°. The measured ratio implies an effective turning track of about 0.371 m in those trials, despite the correct 0.42 m center spacing. Changing only wheel collision width from 0.05 m to 0.01 m in a temporary diagnostic world reduced the 90° and 180° discrepancies to **0.38° and 0.86°** and retained straight agreement. This isolates a tread-contact-geometry effect in the simulator. Force/contact-manifold details and the contribution of individual friction terms remain unmeasured. The temporary wheel variant is a diagnostic, and the navigation launch retains the production rover geometry.

| Controlled trial | Raw position / heading error | LiDAR-corrected position / heading error |
| --- | ---: | ---: |
| Stationary | <0.01 cm / 0.00° | <0.01 cm / 0.00° |
| Straight forward | <0.01 cm / <0.01° | <0.01 cm / <0.01° |
| Straight backward | <0.01 cm / <0.01° | 0.20 cm / <0.01° |
| In-place 90° | 0.01 cm / 11.86° | 0.01 cm / 0.22° |
| In-place 180° | 0.03 cm / 24.10° | 0.22 cm / 0.09° |
| Translate, then turn | 0.03 cm / 11.97° | 0.24 cm / 0.06° |
| L-shaped route | 9.30 cm / 11.86° | 0.39 cm / 0.06° |

The raw results reproduce when localization is active, and the comparison uses simultaneous unmodified wheel, corrected, and evaluation poses. Final speed was effectively zero in all controlled motions. Command segments, elapsed times, displacements, headings and final velocities are in [raw trials](docs/phase4a-wheel.csv), [paired trials](docs/phase4a-corrected.csv), and [tread diagnostic](docs/phase4a-tread-diagnostic.csv).

### Design and interfaces

- **Localization.** Wheel interpolation supplies the pose at scan capture. A bounded coarse-to-fine SE(2) search matches up to 180 scan endpoints to a 2.5 cm likelihood field with capped residuals, a small prior penalty, and a minimum inlier/coverage check. Three stages each evaluate 125 pose hypotheses. A successful match corrects `map → odom`; control propagates from that correction with fresh wheel updates. It needs a known starting region and static structure. Repeated or changed geometry, large starting errors, limited returns, tilted scans and kidnapped-robot events can cause failure or ambiguity. Raw wheel odometry is adequate for straight moves but missed the angular target. Calibrating one track width would bake in a contact-dependent result and leave later drift unobserved. AMCL would provide broader hypothesis tracking at the cost of additional navigation packages and tuning. The existing apartment and known spawn made local scan matching sufficient for these tests.
- **Maps and clearance.** The installed 160 × 136 collision prior has 0.05 m cells, a lower-left `(-4.0,-3.4)` m world/map origin and zero yaw. Positive headings are counter-clockwise about +Z. PGM rows are flipped on load. It projects collisions below 0.32 m, including low colliders outside the LiDAR plane. [The separate 2.5 cm scan-height prior](src/perception_sim/maps/enhanced_lidar_slice.yaml) slices colliders at 0.30 m and approximates rendered LiDAR surfaces. Neither prior is built online. Target-support space, visual occlusion and robot traversability are distinct. A 0.286 m circle encloses the chassis, wheels and rear ball. Planning requires 0.39 m center clearance after subtracting half a cell diagonal; tracking requires 0.35 m. Unknown cells and the grid exterior are blocked.
- **Planning and control.** Eight-connected A* uses metric-equivalent cardinal/diagonal edge costs and rejects diagonals if either orthogonal cell is blocked. Checked straight shortcuts reduce the waypoint count. Path length sums actual emitted segment lengths. Search complexity is `O(V log V)` time and `O(V)` memory for this bounded-degree grid, plus line checks for shortcutting. Waypoint following rotates first, slows near goals and when turning, and latches final-heading control near the goal to avoid oscillating between position and yaw. Caps are 0.22 m/s and 0.48 rad/s. Completion requires a 0.06 m position band, a 0.045 rad heading band and settled wheel velocity.
- **Safety.** At 20 Hz the node checks freshness and timestamp skew, the remaining segment, progress and a wall-clock deadline. Live LiDAR checks a circular swept envelope using a 0.55 s reaction allowance and 0.40 m/s² braking model, with extra radial margin for turns/range noise. Stale data, a blocked segment, lack of progress, timeout or cancellation issue repeated zero commands. A single planar scan can miss low/high or thin objects. The static collision prior covers known colliders, with no guarantee for newly introduced objects outside the scan plane. The process expects exclusive velocity control during a route; forced process death and competing velocity publishers require an independent actuator watchdog or arbiter.

| Interface for Phase 4B | Behavior |
| --- | --- |
| `/navigation/plan` (`nav_msgs/srv/GetPlan`) | Exact start and goal in `map`; omit the start frame to use fresh localization. Empty path means rejected or unreachable. Sum path segments for estimated travel cost. |
| `/navigation/goal` (`geometry_msgs/msg/PoseStamped`) | One map-frame goal with a unit yaw quaternion. A replacement request while moving stops the current route; resend when ready. |
| `/navigation/cancel` (`std_srvs/srv/Trigger`) | Stops the active route. |
| `/navigation/status` (`std_msgs/msg/String`, JSON) | Goal ID, state, reason, path length, planning/matching times, health and `ready_to_observe`. Use `succeeded` and `ready_to_observe` together before a goal-conditioned observation. |
| `/navigation/path`, `/navigation/trajectory`, `/navigation/localized_pose` | Planned path, estimated driven path and capture-stamped LiDAR-corrected pose, all in `map`. |
| `/navigation/map`, `/navigation/map_cells` | Standard OccupancyGrid and the same occupied cells as one batched marker. RViz defaults to the marker because the indexed Map shader failed under WSLg. |

### Runtime verification

Five ROS service calls per case gave these median round trips. The clearance values are conservative static center clearance estimates, including the raster allowance.

| Planning case | Result | Length | Round trip | Clearance |
| --- | --- | ---: | ---: | ---: |
| Direct | Path | 1.00 m | 1.44 ms | 0.573 m |
| Detour around breakfast bar | Path | 3.09 m | 21.36 ms | 0.392 m |
| Through kitchen passage | Path | 3.21 m | 22.74 ms | 0.392 m |
| Inside sofa | Rejected | — | 1.13 ms | — |
| Disconnected island of free cells under dining table | Unreachable | — | 78.04 ms | — |
| Too close to passage edge | Rejected | — | 1.00 ms | — |

| Headless closed-loop route | Result / sim duration | Planned / traveled | Final goal error | Localization error | Estimated min body gap |
| --- | --- | --- | --- | --- | ---: |
| Living, `(-1.00, 0.80, 180°)` | Succeeded / 13.5 s | 1.27 / 1.22 m | 6.11 cm / 2.00° | 0.71 cm / 0.27° | 0.350 m |
| Kitchen, `(2.15, 1.82, 90°)` | Succeeded / 26.7 s | 3.21 / 3.14 m | 5.74 cm / 2.45° | 0.82 cm / 0.05° | 0.139 m |
| Dining, `(2.20, -0.67, -90°)` | Succeeded / 15.1 s | 2.31 / 2.25 m | 5.20 cm / 1.89° | 0.29 cm / 0.10° | 0.210 m |

A separate run from the non-origin kitchen spawn with a 90° initial heading reached the same kitchen goal in 10.6 s, with 5.95 cm goal error, 0.47° heading error and 1.15 cm localization error. [Offset-spawn data](docs/phase4a-kitchen-offset.csv). Travel and endpoint errors use Gazebo truth only in the evaluator. Minimum gap subtracts the enclosing rover circle from distance to static collision boxes over sampled Gazebo poses. Physics contact force was not measured. The first three routes stopped safely before completing because the initial waypoint guard or heading transition was too sensitive near a boundary. [Initial failed trials](docs/phase4a-routes-initial.csv) were retained. The final runs used a separate tracking margin and latched heading control. All three stopped, and simulation ran near real time. Headless per-route median scan-match time was 3.53–4.82 ms. Invalid goals and missing scan input were rejected. Dropping scan relay traffic while moving, a 1.5 s timeout and cancellation all stopped the rover. A physical box inserted into the live path triggered the LiDAR stop, with an estimated 0.22 m gap between the stopped chassis front and the box. [Planning samples](docs/phase4a-plans.csv) and `docs/phase4a-*.csv` contain the full output.

The WSLg run with RGB-D observation and navigation visualization enabled delivered 9.87 Hz RGB/LiDAR and 8.87 Hz depth at 0.987 real-time factor while stationary. It published 68 floor-remote estimates in eight seconds and then reached the living-room goal at 0.994 RTF. Median likelihood-field match time was 5.92 ms on that run. RViz showed 31 fps at screenshot capture. [Navigation RViz screenshot](docs/phase4a-rviz.jpg), [graphical route data](docs/phase4a-gui-route.csv). The indexed occupancy shader failed during the first GUI attempt and the final RViz configuration uses the batched marker instead.

Both packages built and all 16 tests passed (nine existing and seven added). Previous world, launch and search sources match the backup. Arena, original search and Phase 3.5 launch descriptions loaded successfully.

### Launch and repeat

```bash
cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=104 GZ_PARTITION=residential_navigation
LIBGL_ALWAYS_SOFTWARE=1 GALLIUM_DRIVER=llvmpipe QT_QPA_PLATFORM=xcb \
  ros2 launch perception_sim residential_navigation.launch.py target:=floor
```

Use RViz **2D Goal Pose**, or from a second sourced terminal in the same domain:

```bash
ros2 topic pub --once /navigation/goal geometry_msgs/msg/PoseStamped \
  '{header: {frame_id: map}, pose: {position: {x: -1.0, y: 0.8}, orientation: {z: 1.0, w: 0.0}}}'
ros2 service call /navigation/cancel std_srvs/srv/Trigger '{}'
```

For repeated measurements launch with `target:=none gui:=false rviz:=false` and a fresh simulation for each motion sequence. In a second sourced terminal set both the same ROS domain and Gazebo partition:

```bash
python3 src/perception_sim/test/evaluate_navigation.py /tmp/corrected.csv --corrected
python3 src/perception_sim/test/check_navigation.py plans /tmp/plans.csv
python3 src/perception_sim/test/check_navigation.py kitchen /tmp/kitchen.csv
```

Other evaluator cases are `living`, `dining`, `invalid`, `cancel`, `timeout` (launch with `goal_timeout:=1.5`), `stale` (launch with `navigation_scan_topic:=/evaluation/scan`), and `blocked`. Use `enhanced_residential_observation.launch.py` and omit `--corrected` for the wheel-only comparison. The optional [tread diagnostic generator](src/perception_sim/test/prepare_wheel_contact_trial.py) writes a separate file for `residential.launch.py world:=...`; set `GZ_SIM_RESOURCE_PATH` to the installed `perception_sim/models` directory. `audit_enhanced_layout.py --write-map` regenerates both prior rasters.

Added the navigation launch and RViz preset, `residential_navigator`, `navigation.py`, `scan_localization.py`, the LiDAR slice, focused tests and evaluation scripts. Updated package dependencies and installation, the prior-map generator and this document. To return to Phase 3.5, launch `ros2 launch perception_sim enhanced_residential_observation.launch.py target:=floor` under the same rendering settings.


## Phase 4B LiDAR-guided Bayesian viewpoints

The development launch adds an active-search coordinator to Phase 4A. The research objective is to measure whether geometry and belief improve search efficiency relative to fixed and nearest search. The coordinator consumes synchronized target status and capture-stamped positions, live scans, CameraInfo, TF, simulation clock, and navigation pose/status. It issues map-frame navigation goals and cancels them through the existing interface. Phase 4A remains the velocity controller. The original cylinder search, residential world, RGB-D detector, localization, and navigation launches were preserved. The pre-change archive (private archive: `backups/phase4a-source-20261203T052215Z.tar.gz`) has SHA-256 `686ea90ad367958bed96621314358a4225f5fc655ad802acd1d6b364ed759f2b`. Extract it to a separate directory for source recovery.

### Original search and reused design

The [original belief and selector](src/active_lidar_search/active_lidar_search/search.py) used a 0.20 m planar target grid, range-gated cylinder detection, occluded-cell preservation on negative observations, and belief-weighted expected detection minus distance and turn penalties. It generated 32 local positions and screened straight routes with the current scan. Its utility was expected detection, with no entropy calculation. The [original search node](src/active_lidar_search/active_lidar_search/node.py) confirmed two LiDAR circle fits and used scan and odometry inputs. The simulator used target coordinates only to build trial scenes. Phase 4B carries forward the Bayesian miss update and expected-detection objective. The direct LiDAR cylinder model, planar visibility cache, and straight travel assumptions are replaced by RGB-D observation events, 3D static LOS, and obstacle-aware navigation. The shared Phase 4A grid parser, clearance rules, exact A* planner, localization, and follower are reused.

### Three spaces and camera likelihood

- **Navigable space** uses the inflated 5 cm Phase 4A collision map. Forty-two positions on a 0.65 m lattice have 0.445 m of design clearance, including a 0.055 m arrival allowance beyond the 0.39 m planning radius. Eight headings at each position give 336 candidates. Arrival pose and camera heading come from the navigator.
- **Target space** has 729 discrete hypotheses. The 641 floor points use 0.25 m spacing and include low clearances under furniture. At 0.17 m spacing, the elevated points comprise 12 coffee-table, 36 dining-table, 15 breakfast-bar and 25 TV-stand hypotheses. Support and footprint geometry come from 123 conservative collision boxes in the canonical enhanced SDF. Sampled points approximate physically possible placements and do not encode individual remote yaw or fit at every subcell. The marker surface is modeled 0.024 m above its support. The prior is uniform over the represented points with 0.85 total mass. One additional bin carries 0.15 for absence or an off-model target. A budget stop is not an absence determination.
- **Observable space** uses a pinhole projection and exact ray/box slab intersections through static geometry, with a three-pixel image margin, horizontal and vertical bounds, and a nominal base height correction between planar map TF and physical support heights. Camera mount/pitch come from the canonical SDF and calibration from live CameraInfo. After settlement, camera position and orientation are looked up at the capture timestamp. A floor hypothesis can be visible below a table even when its robot center is forbidden. Conversely, some raised surfaces, shelf recesses, and the floor pocket behind the refrigerator can be outside usable views. There is no rendering visibility, segmentation, target pose or target asset input to the planner.

For each represented point, the assumed model is `q_i(v) = V_i × 0.82 × R_i × S_i`. `V_i` gates camera projection and LOS. `R_i = clip((2.40 − d_i)/(2.40 − 0.85), 0, 1)` uses distance in metres. `S_i = clip((A_i − 2)/(12 − 2), 0, 1)` uses approximate apparent marker area in pixels squared, with a projected top face or yaw-averaged side patch. The outside bin has zero prospective detection probability. These are conservative assumptions informed by the observed operating range of the Phase 3 marker detector. They are exposed as launch parameters and are not empirically calibrated from repeated frames.

### Role of live LiDAR and decision cost

Live LiDAR supplies Phase 4A localization and controller stopping. In the coordinator, current hits are transformed into map at their scan timestamps. Returns more than 0.17 m from the 2.5 cm static LiDAR-height prior must have nearby supporting returns in the scan and agree across two recent captures before creating short-lived obstacle evidence. A hit can exclude positions and edges within 0.49 m of its measured XY, and can suppress a camera ray only if it intersects a small measured-height patch (±0.045 m in Z). It adds no opaque column. The physical 3D obstacles remain a separate static prior. Live evidence expires after 0.85 s; no online 3D map is built.

The shared Phase 4A graph and diagonal rules give one multi-goal Dijkstra field per decision. The continuous robot start connects by checked short links to nearby cell centers, avoiding a route-cost jump at a containing-cell boundary. A selected pose must also have an executable route from the shared exact A* planner. If that nominal route crosses live evidence, the coordinator considers the next ranked candidate. The existing controller still plans against its unchanged static map and uses its own live stopping rule. No batch of ROS planning calls or new velocity controller is needed.

`P_detect(v) = Σ_i b_i q_i(v)` is dimensionless. NBV maximizes `P_detect − λ C`, where `C = grid path length + 0.20 m/rad × |wrapped change in heading|`. The heading term approximates part of the time cost of turning. `λ = 0.012 probability/m` trades 1.2 percentage points of expected detection for one equivalent metre. It was set once, with no placement-specific tuning. The fixed policy takes the next reachable pose in a predefined lawnmower position sequence. The nearest policy minimizes path length and breaks ties by heading change and pose ID. Both disregard NBV utility for selection. All three share poses, the initial view, navigation, observer, confirmation, and budget rules.

### Observation policy and logging

The attempts budget includes the initial settled view and each selected navigation request. After navigator success and `ready_to_observe`, the coordinator waits 0.15 simulation seconds and evaluates one 0.80 s observation window. Three distinct negatives spanning at least 0.20 s and capture-time TF are required for a miss. Missing, invalid, mixed, or unconfirmed data preserve the prior. Duplicate frames do not produce multiple updates. Attempted poses are retired and nearly identical stop poses are suppressed. No waypoint is retried after failure.

For a valid negative, `b'_i = b_i (1 − q_i) / Σ_j b_j (1 − q_j)`. Occluded and out-of-view points retain their odds relative to each other. For a positive, two confidence scores of at least 0.35 at capture times separated by at least 0.18 s must produce map-frame points within 0.12 m. Their mean is retained as the target estimate. The confirmed-position update uses `L_i = 0.008 + 0.992 G_i`, where `G_i` is a Gaussian spatial association with standard deviations (0.16, 0.16, 0.07) m. The outside likelihood is `0.008 + 0.15 (1 − max G_i)^4` so off-model measurements can retain outside probability. Both updates normalize `b_i L_i`. The prospective visibility prior cannot veto a sensor-confirmed positive. In development, a geometry-gated positive left an actual sofa observation almost unassimilated; the current measurement likelihood corrects this without changing the detector. Entropy is Shannon entropy in nats including the outside bin.

JSONL records the run prior, one-time cache, every decision and result, and terminal outcome. A decision includes pose, simulation stamp, reachable graph headings, expected probability, travel and rotation costs, utility, timing, runner-up, and a numerical explanation. The result adds navigation/observation status, posterior entropy, outside probability and a registered 3D position if confirmed. Navigation acknowledgements are correlated by goal ID. Explicit cancellation finishes after navigator acknowledgement, with a bounded wait if navigation status is unavailable.

### Computational trade-offs

One-time visibility costs at most a candidate/hypothesis/box product. FOV and range pruning remove most rays before intersection. Cached static visibility stores 336 × 730 float32 entries, 981,120 bytes. The static CSR graph uses 802,292 bytes; hypothesis coordinates and belief weights use 17,496 and 5,840 bytes. These core tables total about 1.73 MiB before map arrays, Python overhead and temporary buffers. Per decision, scoring is linear in the cache size, the grid traversal is bounded by `O(E log V)`, and a short ranked list gets exact A* route verification. Live fixtures add per-view ray patch checks and graph filtering. This representation preserves task-relevant 3D occlusion without dense 3D SLAM or a learned end-to-end policy, and reduces repeated long paths through alternative headings relative to exhaustive enumeration.

### Integration results

| Scene / policy | View attempts | Outcome | Simulation time |
| --- | ---: | --- | ---: |
| Visible floor / NBV | 1 | Confirmed at the initial pose | 1.60 s |
| Coffee table / NBV | 4 | Confirmed after three moves from the default spawn | 21.14 s |
| Coffee table, table-facing start / NBV | 1 | Confirmed at the initial pose | 1.71 s |
| Behind refrigerator / NBV | 6 | Budget exhausted, target unconfirmed | 29.73 s |
| Under sofa / NBV | 6 | Budget exhausted, target unconfirmed | 29.47 s |
| Absent / NBV | 3 | Budget exhausted | 17.00 s |
| Absent / fixed | 3 | Budget exhausted | 26.87 s |
| Absent / nearest | 3 | Budget exhausted | 12.36 s |

All commanded routes in these trials succeeded. The final under-sofa run spent its available views near the center; an earlier cost-sampling run reached a closer view and genuinely confirmed the same placement. The refrigerator blocks the initial camera view, and the nearest modeled hypothesis to the preset has zero detection likelihood across the sampled views. These are feasibility runs; comparative search efficiency needs a balanced set of independent target placements. The missing-observer control produced an invalid observation with exactly unchanged entropy and outside mass. Explicit cancellation and a 6 s wall-time search budget both cancelled in-flight navigation. Runtime graph checks verified subscriptions to scan, localization and target observation, with no simulator pose subscriptions or velocity publisher in the coordinator.

The first absent-run miss moved entropy from 6.02563 to 6.00529 nats and changed the preferred view from 231 to **230** on the same candidate set and costs. View 230 at `(0.225, 0.175, −90°)` had `P_detect=0.02058`, 0.298 m estimated grid travel, 0.314 m heading-equivalent cost and `U=0.01323`. View 219 had higher `P_detect=0.02460`, but its 0.485 m travel and 0.471 m heading cost yielded `U=0.01313`. Its additional predicted detection did not cover the added movement cost at the configured weight. An early experiment exposed sensitivity to small pose shifts across grid-cell boundaries. The current continuous-start connectors removed the discontinuity in a focused test.

In a separate physically modified, absent-target verification scene, two temporary fixtures were added after loading the prior. Ten corroborated live hits excluded 40 eligible headings at the first choice and excluded the static-only winner 230. The planner dispatched view 143 and reached it. The following decision excluded 48 headings. The fixtures live only in the evaluator, and all three policies use the same online evidence rules.

Across 19 dispatched decisions in the unmodified headless test scenes, median latency was **5.33 ms** (2.99–7.76 ms), including median **3.93 ms** for path costs and shortlist route checks and **0.24 ms** for cached visibility weighting. The two live-fixture decisions took 57.9–73.1 ms, with 43.3–56.2 ms spent on visibility and weighting. Initialization of geometry, candidates and the graph took 25–48 ms. The headless one-time visibility cache took 323–394 ms. Dynamic patch intersections dominated the fixture decisions. The RViz capture (private archive: `docs/phase4b/rviz.jpg`) shows the final layout with the static map, scan, path, trajectory, camera frustum, selected heading, and separate amber floor/violet elevated belief layers. Both packages built, all **27 tests** passed, and the Phase 4A world, policies, observer and navigation source files match the backup.

### Remaining limits and follow-up

The static boxes can over-occlude thin openings and the nominal height approximation omits floor-height variation. The marker is range-, orientation- and resolution-dependent. Repeated nearby views may still have correlated misses. The model suppresses repeat visits to nearly the same pose and combines several frames into one update. Dense dynamic changes or blocked nominal A* paths can exclude otherwise useful candidates. The outside probability pools absence with off-model locations. Close utility scores remain sensitive to localization noise and the assumed likelihood.

Phase 4C should compare the three policies on identical held-out placements and budgets, measuring success, traveled distance, time and failure modes. Test coverage near furniture recesses and sensitivity to the likelihood and travel weights before tuning. Phase 5 can then use those validated traces to build the presentation dashboard.

### Commands and files

```bash
cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=105 GZ_PARTITION=residential_active_search
LIBGL_ALWAYS_SOFTWARE=1 GALLIUM_DRIVER=llvmpipe QT_QPA_PLATFORM=xcb \
  ros2 launch perception_sim residential_active_search.launch.py \
  target:=table policy:=nbv max_views:=6 decision_log:=/tmp/phase4b-table.jsonl
```

The log path must be new. Omitting it produces a unique temporary log. Choose `floor`, `behind`, `under_sofa`, or `none` for other target conditions; `fixed` and `nearest` select the baselines. Add `gui:=false rviz:=false` for repeat trials. In a second sourced terminal in the same domain and partition:

```bash
python3 src/perception_sim/test/check_active_search.py /tmp/phase4b-table.jsonl --require-move
PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=src/perception_sim:src/active_lidar_search \
  pytest -q -p no:cacheprovider src/perception_sim/test src/active_lidar_search/test
```

`autostart:=false` enables manual start with `ros2 service call /active_search/start std_srvs/srv/Trigger '{}'`. The evaluator's `--insert-obstacle --shifted-obstacle` uses this mode to introduce two physical fixtures in an otherwise absent-target scenario. For `--cancel-active`, leave autostart enabled. For a missing RGB-D observer, use `observe:=false max_views:=1`. Run each check in its own simulation. Previous launches remain available, including `residential_navigation.launch.py`.

Files added in `perception_sim` include `search_geometry.py`, `viewpoint_search.py`, `search_visualization.py`, `scripts/residential_active_search`, `launch/residential_active_search.launch.py`, `config/residential_active_search.rviz`, and focused evaluation and unit tests. The CMake installation adds the new executable. Phase 4B logs (private archive: `docs/phase4b/`) preserve runtime decisions and development cases.


## Launch

From the workspace root, with the packages built:

```bash
cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=72 GZ_PARTITION=residential_phase1
LIBGL_ALWAYS_SOFTWARE=1 GALLIUM_DRIVER=llvmpipe QT_QPA_PLATFORM=xcb \
  ros2 launch perception_sim residential.launch.py
```

For Phase 3, use the same sourced overlay and software rendering environment. For example:

```bash
export ROS_DOMAIN_ID=79 GZ_PARTITION=residential_phase3
LIBGL_ALWAYS_SOFTWARE=1 GALLIUM_DRIVER=llvmpipe QT_QPA_PLATFORM=xcb \
  ros2 launch perception_sim residential_observation.launch.py target:=floor
```

Append `target:=table` in place of `target:=floor` for the coffee-table placement. The initial camera faces east, so use `/cmd_vel` to manually face the living room for table and sofa observations. To inspect status from a second sourced terminal in the same ROS domain, run `ros2 topic echo /target/status`. Add `marked:=false observe:=false` to preview the plain remote.

For headless operation, append `gui:=false rviz:=false` to the launch command. To repeat the movement check from a fresh residential spawn, source the same overlay and set `ROS_DOMAIN_ID=72` in a second terminal, then run `ros2 run perception_sim check_sim.py`.

Existing entry points remain available as documented in [README.md](README.md). Use distinct ROS domains and Gazebo partitions for concurrent simulations.

```bash
ros2 launch perception_sim arena.launch.py
ros2 launch active_lidar_search search.launch.py
LIBGL_ALWAYS_SOFTWARE=1 GALLIUM_DRIVER=llvmpipe QT_QPA_PLATFORM=xcb \
  ros2 run active_lidar_search demo
```


## Phase 4C search coverage and comparative validation

Phase 4C retains the Phase 4B expected-detection objective, visibility geometry, target detector, candidate set, fixed and nearest policies, and navigation. It exposes a simulation-time budget, a static-scoring ablation switch and trial telemetry. Simulator target poses enter scenario generation and evaluator files only. Recoverable Phase 4B archive (private archive: `backups/phase4b-source-20261203T054748Z.tar.gz`) contains source and Phase 4B evidence. Its SHA-256 is `22f59d204595503ad738fae0044f7e0856bfc588b908ea21070aea73573a46eb`.

### Protocol and metric definitions

The [runner](src/perception_sim/test/run_phase4c.py) expands named suites into fresh Gazebo launches. The pilot assigns one fixed, one nearest and one NBV trial to each of six holdout placements and the absent control. Their poses and yaws were fixed by room and support before running policy outcomes. The development presets are the existing behind-refrigerator and under-sofa targets. Evaluator geometry preflight (private archive: `docs/phase4c/geometry-preflight.json`) checks the remote envelope against conservative collision boxes and checks support height. Each registered holdout passed those checks. Poses are explicit and the runner samples no random values. The seed field is null. Physics scheduling, observer capture and scan-matching jitter can still affect repeatability.

Every pilot trial uses the default rover spawn, six attempts, a 145 s simulation budget after navigator/calibration readiness, a 230 s wall safety limit, one settled initial camera view, and the same capture and confirmation rules from Phase 4B. Each subsequent attempt counts when a navigation goal is dispatched, including goals that fail before observation. All policies accumulate the same Bayesian evidence. NBV uses it for ranking. Fresh simulator, navigator, coordinator and evaluator processes reset trial state. New suite directories and decision files use creation checks to prevent overwriting earlier runs.

- **Success** means the coordinator confirmed an RGB-D estimate. Localization error is evaluated independently as the 3D difference from the configured marked-face center, including its yaw offset. A confirmation with a large error or in an absent scene warrants checking for a false confirmation.
- **Simulation elapsed time** starts at the initial observation decision and includes navigation cancellation until terminal acknowledgement. **Wall runtime** spans launch through evaluator completion, including startup and excluding teardown.
- **Travel** sums native Gazebo rover XY sample increments between the initial decision and terminal timestamp. The operator display estimates travel from localized poses during navigation. Successful viewpoint movements count reached requested poses, including rotation-only goals. Navigation failures count failed, rejected or cancelled goals. Replans count cases that dispatch another candidate after such a result. Invalid observations count evaluated invalid camera windows. A navigation result with no camera window is logged as unavailable.
- **Remaining unobserved mass** is the final posterior sum over represented points that never had nonzero likelihood in a valid negative window. It excludes the absent/outside bin. This measures coverage under the implemented model. Decision latency is the median wall time of dispatched decisions. Initial observation and one-time cache setup are recorded separately.
- **Static-scoring ablation** sets `live_constraints:=false` only for candidate routing and prospective visibility. Live LiDAR localization, navigation safety and the common observation update remain enabled. The fixture evaluator spawns one or two boxes absent from the prior, then allows scan evidence to settle before starting.

### Difficult-placement diagnosis

The geometry auditor applies the existing box LOS, configured marker location and camera calibration. It separately samples 22 points across the top and side patches with facing constraints. Geometric visibility and assumed detection likelihood are separate outputs.

| Phase 4B preset | Reachable candidate headings | At least one clear marker sample | Positive modeled likelihood | Maximum exact / nearest-grid likelihood | Nearest hypothesis error |
| --- | ---: | ---: | ---: | ---: | ---: |
| Behind refrigerator | 336 | 0 | 0 | 0 / 0 | 0.075 m |
| Under sofa | 336 | 48 | 6 | 0.674 / 0.614 | 0.149 m |

The refrigerator hypothesis is geometrically blocked from all **sampled** safe headings in the collision-box model. Representative rendered observations show nearer occluding depths. Visibility from every continuous pose remains untested. The sofa has useful viewpoints. Candidate 195 has exact-location likelihood 0.280 while the nearest grid hypothesis has zero likelihood there. This shows discretization can erase a useful angle. Several longer views have geometric LOS but zero modeled detector likelihood beyond 2.4 m. Autonomous trials confirmed the target from view 228 at roughly 3.5 m, with errors of 2.3 and 2.9 cm on 12- and 20-attempt caps. The six-attempt Phase 4B run missed it from that neighborhood. These confirmations show that the hard cutoff can exclude genuine observations. General long-range reliability still needs calibration.

Several nominal NBV trials initially rotate through headings around `(0.225, 0.175)`. The continuous-pose connector remains active with its grid-boundary continuity regression test. Different headings at the same station can still overlap despite the near-duplicate guard. A coverage fallback was deferred so the pilot compares the stated expected-detection objective.

### Operator controls and repeat commands

From the sourced Jazzy workspace with software rendering if required:

```bash
cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export LIBGL_ALWAYS_SOFTWARE=1 GALLIUM_DRIVER=llvmpipe QT_QPA_PLATFORM=xcb
export ROS_DOMAIN_ID=156 GZ_PARTITION=phase4c_interactive
ros2 launch perception_sim residential_active_search.launch.py \
  target:=under_sofa policy:=nbv max_views:=12 sim_seconds:=145.0 autostart:=false \
  decision_log:=/tmp/phase4c-interactive.jsonl
```

In a second sourced terminal with the same ROS domain:

```bash
ros2 service call /active_search/start std_srvs/srv/Trigger '{}'
ros2 topic echo /active_search/status
ros2 service call /active_search/cancel std_srvs/srv/Trigger '{}'
```

Status includes state, termination reason, estimated travel, elapsed simulation time, attempt count, last observation, entropy, and the selected expected detection probability and utility. For restart, stop the launch, choose a new log path and relaunch. Choose `fixed`, `nearest` or `nbv` through `policy`, set the two budgets with `max_views` and `sim_seconds`, and provide a preset or `target:=x,y,z,yaw_deg` for simulation evaluation. The RViz preset retains the two belief layers and adds an optional teal dot overlay for support points tested by a valid negative. It leaves unknown or occluded points distinguishable from tested points without interpreting weak belief as evidence of occlusion.

```bash
python3 src/perception_sim/test/run_phase4c.py pilot /tmp/phase4c-pilot --domain 120
python3 src/perception_sim/test/run_phase4c.py budget /tmp/phase4c-budget --domain 120
python3 src/perception_sim/test/run_phase4c.py lambda /tmp/phase4c-lambda --domain 120
python3 src/perception_sim/test/run_phase4c.py ablation /tmp/phase4c-ablation --domain 120
python3 src/perception_sim/test/aggregate_phase4c.py /tmp/phase4c-results.csv \
  /tmp/phase4c-pilot /tmp/phase4c-budget /tmp/phase4c-lambda /tmp/phase4c-ablation
python3 src/perception_sim/test/diagnose_phase4c.py /tmp/phase4c-geometry.json
ROS_DOMAIN_ID=153 python3 src/perception_sim/test/probe_phase4c.py --launch \
  under_sofa /tmp/phase4c-sofa-probe -- '-2.375,0.825,135' '-2.375,0.175,135'
```

Run the suites sequentially and reserve the corresponding ROS domain ranges. The runner uses private Gazebo partitions and headless rendering by default. Use `--scenarios` to select complete three-policy blocks. Launch and process failures are recorded as incomplete. Diagnostic probes send predefined navigation goals from the evaluator with the operational search coordinator absent.

### Representative rendered visibility

The probe compares projected samples with aligned depth at each capture timestamp. A sample is depth-consistent within 4 cm and nearer depths indicate foreground occlusion. Samples close to the floor or table edge can also hit support material or straddle pixels. The detector column counts captured frames with both an RGB match and valid depth back-projection. These frame counts describe repeatability at one pose. The independent unit in the pilot is the scenario run.

| Camera view | Paired frames with valid target localization | Median in-frame / clear box rays | Median depth-consistent / nearer samples |
| --- | ---: | ---: | ---: |
| Open floor, initial east-facing view | 10/10 | 22 / 22 | 19 / 0 |
| Floor, approached at a different heading | 11/11 | 22 / 22 | 21 / 0 |
| Refrigerator, initial view | 0/11 | 22 / 0 | 0 / 22 |
| Refrigerator, closer east-facing view | 0/11 | 22 / 0 | 0 / 22 |
| Refrigerator, southeast approach | 0/11 | 22 / 0 | 0 / 22 |
| Sofa, initial view | 0/11 | 0 / 0 | 0 / 0 |
| Sofa, close oblique candidate 251 | 11/11 | 22 / 22 | 18 / 0 |
| Sofa, candidate 195 at longer range | 11/11 | 22 / 22 | 16 / 0 |
| Sofa, distant west-facing candidate 228 | 12/12 | 22 / 22 | 20 / 2 |
| Coffee table, initial east-facing view | 0/12 | 0 / 0 | 0 / 0 |
| Coffee table, oblique and near level with the surface | 11/11 | 22 / 22 | 2 / 0 |
| Coffee table, west-facing and partially screened | 11/11 | 22 / 22 | 18 / 4 |

All requested movements in this table reached the probe poses. Median marker confidence under the sofa fell from 0.97 in the close probe to 0.54 in the distant probe. The elevated near-level view demonstrates that sparse projected depth agreement can still be sufficient for the detector. The other table approach shows that collision boxes can miss the nearer geometry of some rays. Aligned RGB, millimetre PNG and float depth captures (private archive: `docs/phase4c/visibility-clean/`) accompany the underlying per-frame probe records. An earlier probe attempt reused a DDS domain while an owned launch had leftover children. Mixed timestamps invalidate those initial captures. They are retained under development probes (private archive: `docs/phase4c/visibility/`) and the fresh trials use unique domains and a one-clock/one-RGB-publisher check.

For recovery, extract the archive into a separate directory and compare before restoring any file. The arena, original active LiDAR search, apartment, target models, enhanced observation launch and navigation launch are byte-identical to the archive.

### Live LiDAR ablation

The target was absent in each fixture scene. Both conditions kept Phase 4A localization and live stopping enabled. Both nominated moves reached in every settled trial. There were zero navigation failures and zero navigation-failure replans.

| Fixture scene | Scoring | Dispatched candidate IDs | Excluded headings by decision | Median dispatched latency |
| --- | --- | --- | --- | ---: |
| One box | Static | 230, 228 | 0, 0 | 5.2 ms |
| One box | Static plus live constraints | 219, 221 | 16, 16 | 52.2 ms |
| Two boxes | Static | 230, 228 | 0, 0 | 5.2 ms |
| Two boxes | Static plus live constraints | 143, 141 | 40, 48 | 67.5 ms |

The added latency was about 47 ms and 62 ms respectively. Live-ray visibility weighting took 31–48 ms per live decision. The extra cost produced clear viewpoint changes in both scenes. Since all four settled runs reached the three-attempt cap in absent scenes, the result establishes a decision effect without measuring a detection advantage. An early ablation (private archive: `docs/phase4c/ablation-runtime/`) issued Start immediately after fixture insertion. Its live condition took one move and then stopped with 335 headings excluded. That illustrates sensitivity to evidence arriving during departure and motivates checking short feasible escape moves in a later phase. The settled ablation (private archive: `docs/phase4c/ablation-repeat/`) allowed four wall seconds for transport and scan evidence to settle before Start. Each condition used that same delay.

A targeted partial-occlusion probe (private archive: `docs/phase4c/partial/under_sofa/`) at candidate 115 saw 16 of 22 sample rays geometrically clear at the reached pose. Aligned depth had a median 16 samples within 4 cm and two nearer samples. All 10 paired frames localized the marker, with confidence 0.3625, just above the 0.35 confirmation threshold. It supplies a borderline example of geometric visibility still allowing localization. The development data are too small to fit a marker likelihood curve.

### Regression and operator checks

Both packages built and **31 tests** passed, including the previous 27. All seven launch descriptions loaded (private archive: `docs/phase4c/launch-descriptions.log`). Runtime controls (private archive: `docs/phase4c/controls/`) verified that cancellation and a 5 s simulation deadline cancelled an in-flight navigator goal. The deadline completed at 5.158 simulation seconds including acknowledgement. With the observer disabled, the sole attempted window was invalid and entropy stayed exactly 6.025631760013351 nats with outside mass 0.15. The runtime graph audit found the expected scan, localization and target-observer subscriptions, with velocity authority in the navigator and no simulated pose inputs to search. Fresh trials reset the prior, decision counter and navigation state. The one-shot Start service accepted a manual start and denied another start in the same process. Gazebo (private archive: `docs/phase4c/operator/gazebo.jpg`) and RViz (private archive: `docs/phase4c/operator/rviz.jpg`) ran under WSLg. The RViz screenshot shows the existing belief display and target annotation during a negative observation.

Changed existing files are the active-search launch, coordinator, visualization module, RViz preset and runtime checker. New evaluator files are `run_phase4c.py`, `phase4c_metrics.py`, `aggregate_phase4c.py`, `diagnose_phase4c.py`, `probe_phase4c.py` and `test_phase4c.py` under `src/perception_sim/test`. Experimental outputs live under `docs/phase4c`. The source backup and this document complete the workspace deliverables.

```bash
colcon build --packages-select perception_sim active_lidar_search --symlink-install
PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=src/perception_sim:src/active_lidar_search \
  pytest -q -p no:cacheprovider src/perception_sim/test src/active_lidar_search/test
```

Infrastructure logs (private archive: `docs/phase4c/infrastructure/`) preserve initial sandbox transport failures and a ROS log-directory permission failure. Two later six-attempt captures stopped before evaluation because the development subscriber passed an unsupported callback shape. The callback was corrected and the shared 0.012 sensitivity runs provide replacement six-attempt conditions. Two earlier budget traces also wrote duplicate dispatch rows; the original rows are retained and the metrics reducer uses the decision index to count each dispatch once.

### Held-out pilot outcomes

| Held-out scene | Fixed route | Nearest unvisited | Belief-based NBV |
| --- | --- | --- | --- |
| Hall floor | Miss, 6 | Confirmed, 2 | Confirmed, 1 |
| Living-room clutter | Confirmed, 5 | Confirmed, 5 | Confirmed, 4 |
| Coffee-table surface | Miss, 6 | Confirmed, 5 | Confirmed, 4 |
| Dining-area clutter | Confirmed, 3 | Miss, 6 | Miss, 6 |
| Kitchen-area clutter | Miss, 6 | Confirmed, 2 | Miss, 6 |
| Sofa edge | Miss, 6 | Miss, 6 | Confirmed, 3 |

Numbers are attempts including the initial view. Target-present success was **2/6 fixed, 4/6 nearest, 4/6 NBV**. Across successful runs, median simulation time was 30.64, 14.21 and 18.59 s, and median distance was 2.402, 0.233 and 0.232 m respectively. The three jointly successful nearest/NBV pairs were hall, living and coffee. Their NBV-minus-nearest time differences were −5.54, +0.31 and −0.01 s. Closest-first found the kitchen placement that NBV missed. NBV found the sofa-edge placement that closest-first missed. The sole three-way success was living-room clutter. The sample does not establish policy superiority. Short budgets can keep both methods near their first lattice station, while the fixed sequence's first flight goes to a more distant station. Treat success counts as the primary pilot comparison and successful-run medians as conditional summaries.

The first graphical floor trial started during unreliable initial captures, logged a zero-frame invalid window and used its three-attempt budget. A repeat table-facing operator trial (private archive: `docs/phase4c/operator-confirmed/`) waited for a fresh detector stream before Start and confirmed in one view at 1.17 simulation seconds. It includes a confirmed RViz view (private archive: `docs/phase4c/operator-confirmed/rviz.jpg`) and Gazebo overview (private archive: `docs/phase4c/operator-confirmed/gazebo.jpg`).

All three absent controls exhausted six attempts without a false confirmation. Fixed, nearest and NBV left 0.687, 0.671 and 0.621 posterior mass respectively in represented points untested by valid negatives. Their elapsed simulation times were 39.19, 24.87 and 29.09 s. Across all 21 pilot runs there were six invalid observation windows and zero navigation failures. The 79 dispatched decisions had median 4.81 ms planning latency (range 2.83–23.18 ms), including median 3.98 ms path cost and route checks and 0.275 ms cached visibility weighting. The one-time visibility cache took 355 ms median (309–636 ms). Cache and graph memory remain at Phase 4B levels with 730 additional bytes for the coverage mask. The raw pilot (private archive: `docs/phase4c/pilot-runtime/`) contains launch output, rover truth tracks, detector status, decision traces and trial summaries.

An earlier graphical teardown interrupted a Python ROS callback and RViz reported a shutdown exception. Coordinator signal handling now requests shutdown through the event loop. In a dedicated interrupt check (private archive: `docs/phase4c/shutdown-check/`), SIGINT during navigation acknowledged cancellation and the coordinator exited cleanly. The RViz shutdown exception was observed after the confirmed image and terminal result had been captured.

### Recommendations for the final benchmark

Use repeated, paired trials across starting poses and remote orientations, and rotate policy order to reduce execution-order effects. Record whether an independent evaluation probe can see each placement and retain occluded and absent cases as separate controls. Report overall confirmation and false-confirmation rates, then time and distance with budget failures visible in censored time-to-detection summaries. Before tuning the detection likelihood, measure range and orientation over distinct sofa and table viewpoints, including the borderline confidence regime. Evaluate a target-independent coverage fallback as its own configured policy on development scenes, with the current objective retained as a control. For dynamic obstacles, increase the number of fixture/target combinations and test deliberate escape moves when the live filter eliminates the starting connectors.

The pilot was sequential across policy trials. Some trials overlapped a separate short probe or GUI verification in another ROS domain. Measured wall runtimes and planning latencies therefore describe this WSL2 session. A controlled timing benchmark should run with exclusive simulator resources.

### Observation budget sensitivity at λ = 0.012

| Placement | Cap | Result | Attempts / reached moves | Simulation time | Travel | Final entropy | Untested mass |
| --- | ---: | --- | ---: | ---: | ---: | ---: | ---: |
| Behind refrigerator | 6 | Budget exhausted | 6 / 5 | 29.16 s | 0.231 m | 5.898 | 0.622 |
| Behind refrigerator | 12 | Budget exhausted | 12 / 11 | 64.80 s | 1.926 m | 5.764 | 0.508 |
| Behind refrigerator | 20 | Budget exhausted | 20 / 19 | 115.80 s | 3.619 m | 5.564 | 0.419 |
| Under sofa | 6 | Budget exhausted | 6 / 5 | 29.23 s | 0.233 m | 5.920 | 0.656 |
| Under sofa | 12 | Confirmed | 3 / 2 | 16.35 s | 0.228 m | 5.391 | 0.735 |
| Under sofa | 20 | Confirmed | 4 / 3 | 18.17 s | 0.228 m | 5.379 | 0.744 |

The six-attempt rows are the corresponding development sweep runs. All trial caps include the common initial view and use the 145 s simulation limit. The refrigerator trials covered more modeled space with more attempts, without a confirmed target. The sofa successes occurred before attempt six in two fresh runs. The difference from the six-attempt miss therefore supports sensitivity to the realized trajectory and image sequence. These single trials cannot isolate a benefit from increasing the cap. Longer-budget traces and captures (private archive: `docs/phase4c/budget-runtime/`).

### Travel-cost sensitivity

| λ (probability per equivalent metre) | Behind refrigerator | Under sofa |
| --- | --- | --- |
| 0.000 | Miss, 6 views, 89.35 s, 7.575 m | Miss, 6 views, 83.79 s, 6.164 m |
| 0.006 | Miss, 6 views, 43.84 s, 0.954 m | Confirmed, 2 views, 12.38 s, 0.402 m |
| 0.012 | Miss, 6 views, 29.16 s, 0.231 m | Miss, 6 views, 29.23 s, 0.233 m |
| 0.024 | Miss, 6 views, 29.23 s, 0.229 m | Confirmed, 3 views, 16.41 s, 0.230 m |

Zero movement penalty broadened travel without confirming either placement. At 0.006 the first requested view shifted from near-start rotation to another station and confirmed the sofa target. At 0.024 the confirmed view was among the poses that the default policy also attempted in its miss trial. The outcomes depend on capture and pose repeatability. Keep λ at 0.012 for the reference policy and preregister repeated development runs before changing its default. The held-out pilot used the original value throughout. Sensitivity traces and RGB-D captures (private archive: `docs/phase4c/lambda-runtime/`).

The [combined CSV](docs/phase4c/results.csv) collects per-run metrics across the pilot, budget, weight and ablation suites. It includes the two incomplete capture attempts and the early obstacle trial. Its reducer checks attempt counts, duplicate candidate dispatches, invalid-observation invariance and the runtime graph where recorded. Prior phase evidence and the raw development logs remain in their original directories or in the Phase 4C infrastructure folder.


## Phase 5 final validation

The [engineering guide](docs/phase5/TECHNICAL_GUIDE.md) explains the ROS graph, frame conventions, spatial priors, controller, belief and cost calculations, failure modes, and presentation sequence. The Phase 4C backup (private archive: `backups/phase4c-source-20261203T061902Z.tar.gz`) includes source and previous experiments. SHA-256 is `eabb6c21c298756def2b4c6be81ee9ad0328c2052cca719a23ac02703c2ebabe`.

### Sensor calibration and frozen protocol

Calibration comprised 19 stations and 217 paired RGB-D frames. Seventeen stations had samples in the camera FOV. Headless calibration reused the actual RGB-D frames and color-marker detector at floor, table and sofa placements, with separate navigation probes and no operational search coordinator. Two floor runs held placement and requested camera stations fixed while changing marker yaw from 25° to 105°. Gazebo rover pose was used only to calculate probe distance and projected sample geometry. Depth consistency describes rendered rays. The detector column describes paired-frame localization and a separate two-frame score threshold check. Repeated frames are correlated, and the offline two-frame criterion does not substitute for the operational TF and spatial-consistency confirmation.

Near 2.92–2.96 m, the 105° floor marker localized in 11/11 frames with median confidence 0.538, while the 25° marker localized in 0/11 despite geometrically clear model rays. At about 3.51 m the 105° marker localized in 12/12 frames, with median confidence 0.325 and no two-frame threshold pass. At 3.56 m the other yaw localized in 0/11. A sofa probe at 2.28 m localized in 11/11 frames despite partial occlusion. The sofa station at 3.50 m missed in this run, whereas the corresponding Phase 4C probe succeeded. These observations favor a joint pose, orientation and size study over fitting a distance-only replacement to a few placements. The original conservative 2.4 m planning likelihood remains in use. Camera confirmation can still succeed when the prior assigns zero model probability.

See the [calibration CSV](docs/phase5/calibration.csv), paired camera captures (private archive: `docs/phase5/calibration/`) and detection-range figure (private archive: `docs/phase5/figures/04-detection-range.png`). The freeze record (private archive: `docs/phase5/freeze.json`) fixes the original likelihood, 0.012 cost weight, seven attempts, 75 s simulation deadline and candidate, prior and safety configuration before the benchmark. The 12 target-present holdouts and two absent starts use fixed positions and orientations and three existing spawn poses. Collision-box/support preflight passed for all 12 target placements. The headless runner uses a fresh process, separate DDS domain and Gazebo partition per run. It executes one policy at a time and rotates the order per configuration. Gazebo timing and camera scheduling still vary across repeats.

### Operator instructions

```bash
cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=164
export LIBGL_ALWAYS_SOFTWARE=1 GALLIUM_DRIVER=llvmpipe QT_QPA_PLATFORM=xcb
python3 -m perception_sim.demo_dashboard
```

The dashboard uses Tk and the ROS status/service interfaces. **Start Search** opens the apartment and waits for an active camera stream before submitting Start. **Cancel Search** requests the coordinator's cancellation service. **Restart Trial** closes the owned process and loads a fresh world, estimator and belief, leaving Start available for the next trial. Choose the target, policy and view cap before Start or Restart. The target control belongs to the simulator launcher. A progress status panel reports selected viewpoint, confirmation, elapsed simulation seconds, estimated distance, counts, expected detection, utility, entropy and planning latency. The dedicated RViz preset shows the consistent legend and keeps the dense point cloud optional.

For the unexpected-obstacle demonstration, use a separate ROS domain and matching Gazebo partition in both terminals. In the first terminal:

```bash
export ROS_DOMAIN_ID=166 GZ_PARTITION=phase5_obstacle_demo
ros2 launch perception_sim residential_active_search.launch.py \
  target:=table policy:=nbv max_views:=7 sim_seconds:=75.0 presentation:=true \
  autostart:=false decision_log:=/tmp/phase5-obstacle-live.jsonl
```

In the second sourced terminal:

```bash
export ROS_DOMAIN_ID=166 GZ_PARTITION=phase5_obstacle_demo
python3 src/perception_sim/test/check_active_search.py \
  /tmp/phase5-obstacle-live.jsonl --insert-obstacle --shifted-obstacle --settle-wall 4
```

For the static-scoring comparison, perform a fresh launch with `live_constraints:=false` and a new decision log path, then give that path to the obstacle evaluator. The motion safety and localization gates remain active.

### Run and regenerate

Use a sourced workspace and new output directories. Keep the suite domain ranges separate from other simulations.

```bash
python3 src/perception_sim/test/run_phase5.py calibration /tmp/phase5-calibration --domain 174
OPENBLAS_NUM_THREADS=1 python3 src/perception_sim/test/run_phase5.py \
  benchmark /tmp/phase5-benchmark --domain 85
python3 src/perception_sim/test/run_phase5.py demo /tmp/phase5-demo --domain 188
python3 src/perception_sim/test/run_phase5.py live /tmp/phase5-live --domain 194
python3 src/perception_sim/test/report_phase5.py docs/phase5
```

Files added include the dashboard module and dedicated RViz preset; frozen benchmark, fixture, evidence, screenshot and control-check tools in `src/perception_sim/test`; and the [guide](docs/phase5/TECHNICAL_GUIDE.md). Existing active-search launch and coordinator gained opt-in presentation and fresh-scan recovery plus status fields. The Phase 4C runner and checker gained backward-compatible evaluation options. Simulator worlds, assets, sensor drivers, navigation controller, maps, baseline policies and default likelihood were preserved.

### Final target-present benchmark

| Policy | Confirmed | Nominal 95% Wilson interval | Median time among confirmations | Median actual travel among confirmations |
| --- | ---: | ---: | ---: | ---: |
| Fixed route | 2/12 | 5–45% | 16.26 s | 1.830 m |
| Nearest unvisited | 7/12 | 32–81% | 20.37 s | 0.229 m |
| Bayesian NBV | 8/12 | 39–86% | 19.52 s | 0.229 m |

All 36 target-present runs returned terminal outcomes. NBV and nearest both confirmed seven configurations and both missed four. NBV alone confirmed the west dining placement on attempt seven. Relative to fixed route, six pairs confirmed only with NBV, two confirmed with both and four confirmed with neither. These configurations were chosen for coverage of geometries and starts. The nominal intervals and exact paired sign calculations are descriptive on this set. The NBV-nearest comparison has one discordant pair, and the results do not establish superiority over nearest. Fixed's two successful runs are a different subset, so its conditional time median does not represent overall efficiency. The largest confirmation error relative to the configured marked-face center was 3.17 cm. The refrigerator stress configuration (same recess as the development preset, with changed yaw and start) remained unconfirmed by every policy.

[Per-run CSV](docs/phase5/benchmark.csv), [paired metrics](docs/phase5/paired.csv), raw logs (private archive: `docs/phase5/benchmark/`) and [figures](docs/phase5/figures/) preserve outcomes and the efficiency of both confirmed and unsuccessful runs. Time is measured from the first observation event in simulation time. Travel sums the evaluation-only native Gazebo XY track, including the effect of actual motion. Wall time includes startup, and decision latency excludes the initial observation and one-time cache construction.

All six absent trials reached seven attempts without false confirmation. The protocol and graph audit (private archive: `docs/phase5/benchmark-audit.json`) checks one simulator clock per run, a shared fresh prior, all expected cases and policy orders, and no simulator pose input or velocity output from the coordinator. It found 17 confirmed, 221 valid negative and six invalid windows. Invalid windows preserved belief. There were zero navigation failures in the benchmark. Median latency across 202 dispatched decisions was 4.28 ms (2.62–36.97 ms). Median path and route-check time was 3.58 ms, cached-visibility weighting 0.239 ms and one-time cache construction 326 ms. Across the seven shared nearest/NBV confirmations, median paired simulation-time difference was zero seconds at the logged precision. The earlier standalone observer teardown exception occurred after termination was logged and the affected evaluation completed.

### Classroom demonstration

The selected presentation scenario is the marked remote on the coffee table with the rover at the default spawn. It was chosen from earlier validated moving demonstrations and kept separate from the held-out benchmark. In three fresh WSLg launches, the reference NBV policy confirmed on attempt four every time, after reaching three requested views. Simulation times were 20.72, 20.51 and 20.45 s, with about 0.23 m of translation plus the view rotations. The runs finished faster than the 30–60 s presentation target at the reference controller speed. Allow startup and time to explain the visualization during the live demonstration. The saved RViz confirmation (private archive: `docs/phase5/demo/00-classroom-table-nbv/rviz.jpg`), Gazebo view (private archive: `docs/phase5/demo/00-classroom-table-nbv/gazebo.jpg`) and complete run directory (private archive: `docs/phase5/demo/00-classroom-table-nbv/`) are the presentation fallback. Show them as saved evidence if necessary.

### Live LiDAR and blockage recovery

| Fixture | Scoring | First dispatched view | Eligible headings before shortlist checks | Outcome | Median dispatched decision |
| --- | --- | ---: | ---: | --- | ---: |
| East box | Static | 230 | 336 | Confirmed in 4 attempts, 20.45 s | 5.32 ms |
| East box | Live | 219 | 320 | Confirmed in 2 attempts, 12.07 s | 63.08 ms |
| Two boxes | Static | 230 | 336 | Budget exhausted in 7 attempts, 33.37 s | 4.46 ms |
| Two boxes | Live | 143 | 296 | Confirmed in 5 attempts, 28.20 s | 51.65 ms |

All 14 dispatched navigation requests in those four runs reached their viewpoints, with zero navigation failures and zero failure-triggered replans. The first live decisions excluded 16 and 40 headings, and the dynamic visibility weighting took 44.78 and 49.81 ms respectively. Live LiDAR changed the selected view in both fixtures and confirmed the target sooner in the first pair and within budget in the second. Two paired scenes establish an effect in those setups. Localization and motion stopping were enabled on both sides.

A near-start fixture blocked all 336 headings because the inflated residual mask covered the start region. The original behavior stopped after the first observation and dispatched no goal. The optional `recover_live:=true` waited 0.9 simulation seconds, checked two distinct fresh transformed scans and recomputed once using the same guards. When the evaluator removed the fixture after the block, fresh scans showed zero residual hits and six requested views reached their goals. In the persistent fixture run, eight residual hits still blocked all views after the retry. The coordinator issued no move and stopped with `no_reachable_view`. The original behavior remains the default. No blockage trial contained a target.

The secondary WSLg demo used the two-box live condition, chose view 143 first and confirmed at 28.13 simulation seconds. First selected view in RViz (private archive: `docs/phase5/obstacle-demo/rviz-decision.jpg`), Gazebo fixture view (private archive: `docs/phase5/obstacle-demo/gazebo-decision.jpg`), headless ablation traces (private archive: `docs/phase5/live/`) and [comparison CSV](docs/phase5/live.csv) are kept separately.

### Engineering verification and remaining limits

Both packages built, all 33 tests passed and the seven previous launch descriptions loaded. The dashboard test invoked Start, cancelled during navigation, observed wheel odometry of 0.0 m/s and 0.0 rad/s after stopping, and restarted into a fresh nearest-policy trial with zero attempts, zero elapsed time and the original prior. Start then ran the selected absent scene to its three-attempt cap. The dashboard states (private archive: `docs/phase5/dashboard-check/controls.json`), [regression log](docs/phase5/regression.log) and safety checks (private archive: `docs/phase5/safety/`) retain that evidence. In a separate five-second deadline check, the in-flight navigator goal was cancelled and termination arrived at 5.176 simulation seconds. With the observer disabled, the one evaluated camera window was invalid, and both entropy and outside mass stayed at their initial values.

The marker detector is specific to this simulated target. The visibility cache approximates furniture with collision boxes and can reject useful long-range views. A conservative live clearance mask can temporarily reject all routes. An escape maneuver remains outside this implementation. The preset suites establish reproducible simulation behavior on one apartment. Generalizing to other environments requires new layouts, starts, orientations, and repeated sensor observations. Earlier raw failures and the original classroom and residential launches remain available.

See [presentation-ready PNG/SVG figures](docs/phase5/figures/), [calibration data](docs/phase5/calibration.csv), safety and benchmark audit (private archive: `docs/phase5/benchmark-audit.json`), and the [complete source inventory](docs/phase5/TECHNICAL_GUIDE.md). To restore Phase 4C, extract its source archive into a separate directory and compare before applying changes.

The final dashboard screenshot (private archive: `docs/phase5/dashboard-final/dashboard.jpg`) shows the verified finished-trial display. The repeat control trace (private archive: `docs/phase5/dashboard-final/controls.json`) records cancellation and stopped wheel odometry, the fresh prior on restart, and the subsequent budget termination.


## Phase 5 extension · Environment B multi-room apartment

Environment A is the original 7.60 × 6.40 m open-plan apartment and its completed Phase 5 benchmark. Its canonical world, maps, original launch defaults, likelihood, hypotheses and prior experiments were preserved. Full Environment A backup (private archive: `backups/phase5-environment-a-20261203T070103Z.tar.gz`), SHA-256 `f57890e984a2615a9ac8e3312ee72d89117288784aee21d4fc288e1512c8dc4c`.

Environment B provides a 10 × 8 m internal footprint with an east–west hallway, living room, kitchen, bedroom and dining room. Four 1.50 m hallway openings and two 1.45–1.47 m cross-room openings create alternative routes. The 0.16 m walls and 2.10 m doorway clearance are both rendered and collidable. The Gazebo configuration uses a steep cutaway-style view over a roofless apartment. The wall geometry stays opaque in the robot views. The textured sofa, television and stand, tables, chairs, kitchen cabinetry and refrigerator reuse existing meshes. A frame, mattress, duvet, pillows and bedside cabinet use lightweight box geometry.

The [canonical SDF](src/perception_sim/worlds/multiroom_residential.sdf), [5 cm collision prior](src/perception_sim/maps/multiroom_collision.yaml) and [2.5 cm LiDAR-height slice](src/perception_sim/maps/multiroom_lidar_slice.yaml) are reproducible with `build_environment_b.py`. The same A* planner, scan matcher, controller, RGB-D observer, Bayesian update and expected-detection objective run in either environment. `Scene.load` derives the floor lattice from the canonical slab dimensions and includes the bedside support where present. The coordinator rebuilds the visibility cache in memory from the B geometry when camera calibration arrives. The launch generates a different simulator-only world for the chosen [target placement](src/perception_sim/perception_sim/multiroom_scenarios.py). The coordinator reads the canonical world and map only.

### Geometry and physical verification

The final layout has **1,135 hypotheses and 448 candidate headings**, versus 729 and 336 in A. The adjusted bedside location accounts for the difference from the initial 456-heading layout check. All 448 are reachable from the default hallway spawn in the static travel graph. Counts are 144 hallway, 72 living, 88 kitchen, 56 bedroom and 88 dining. A* routes from spawn to representative points in the four rooms are 3.02–3.93 m and have at least 0.392 m sampled grid clearance. The two cross-room paths also pass through their corresponding partition openings without using the hallway. These are grid-based clearances rather than contact measurements.

All eight target-present presets passed footprint/support and nonintersection checks. The 72-heading static check found zero clear marker rays from spawn for five presets. Some marker samples on the bedroom-side presets and the under-dining variant can have a geometric ray through an opening. Geometric visibility alone does not establish a usable detector view. The geometry audit (private archive: `docs/environment-b/geometry.json`) records each scenario, routes and candidates. Use `audit_multiroom.py geometry /tmp/multiroom-geometry.json` to reproduce it.

### Launch and repeat

```bash
cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=180 GZ_PARTITION=multiroom_manual
export LIBGL_ALWAYS_SOFTWARE=1 GALLIUM_DRIVER=llvmpipe QT_QPA_PLATFORM=xcb
ros2 launch perception_sim multiroom_search.launch.py \
  environment:=b target:=table policy:=nbv travel_weight:=.0015 \
  max_views:=16 sim_seconds:=130.0 decision_log:=/tmp/multiroom-manual.jsonl
```

The standalone launch starts automatically. Set `autostart:=false` to use the existing `/active_search/start` service. In B the wire topics, TF and evaluator world name remain compatible with A. Use fresh DDS domains and Gazebo partitions for concurrent or repeated work. Set `gui:=false rviz:=false` for headless runs.

```bash
python3 src/perception_sim/test/run_multiroom.py pilot /tmp/multiroom-pilot --domain 145
python3 src/perception_sim/test/run_multiroom.py demo /tmp/multiroom-demo \
  --target table --travel-weight .0015 --domain 180
ROS_DOMAIN_ID=178 python3 src/perception_sim/test/audit_multiroom.py verify \
  /tmp/multiroom-verify --target table
```

The B pilot freezes the original 0.012 travel penalty across policies and rotates execution order. Every policy gets the same 16 attempts and 130 s simulation deadline, including the initial view. Cases are one selected support or floor placement per room and a separate absent control. B uses the hallway spawn at `(-0.1, 0, 0 rad)`. The A Phase 5 benchmark used 12 target configurations, three starts, seven attempts and 75 s, so the two benchmarks serve as separate comparisons within their own environments. Room visits in the B evaluator count distinct room regions entered by the native Gazebo XY track. The hallway itself is excluded from the room count, and a visit may be a traversal rather than an observation.

A target-independent ranking check after a modeled negative at spawn explained why the reference weight favors hallway moves. At 0.012 the top five candidates were all in the hallway. At 0.0015 two living-room viewpoints ranked ahead of the best hallway viewpoint. The demonstration uses the lower penalty to illustrate a room-scale trade-off. It uses the same utility and makes autonomous decisions. The demo weight is separate from the pilot.

### Sensor and localization observations

The robot reached waypoints in the living room, kitchen, dining room and bedroom under the normal navigator. With the rover still in the hallway, the measured LiDAR side ranges were about 0.883 m north and 0.848 m south. The north-facing RGB-D center patch measured about 0.701 m from the camera, consistent with its forward offset and pitch looking at the same wall. No positive localization occurred in 76 time-aligned coffee-table frames or 81 kitchen frames across their eight headings. Timestamp-aligned localization comparisons against Gazebo truth across the table verification route had 0.50 cm median and 1.64 cm maximum localization error. Heading error was 0.052° median and 0.243° maximum. The headless checks advanced at approximately 0.99× real time while the pilot was also running. Table verification (private archive: `docs/environment-b/verify-table/runtime.json`) and kitchen verification (private archive: `docs/environment-b/verify-kitchen/runtime.json`) include RGB, depth and per-view measurements.

The longer autonomous WSLg stress demonstration (private archive: `docs/environment-b/demo/00-kitchen_floor-nbv/`) took 8.88 m of actual travel. NBV entered the living room, returned to the hallway and entered the bedroom while searching for the kitchen target. It reached eight of nine requested viewpoints and stopped by cancelling the final move at 130.16 simulation seconds. No target was confirmed. After an invalid startup window, eight valid negative windows changed entropy from 6.4019 to 6.2720 nats. The run is a negative-result example of route selection and belief updates, separate from the paired pilot. Gazebo view (private archive: `docs/environment-b/demo/00-kitchen_floor-nbv/gazebo.jpg`) and RViz view (private archive: `docs/environment-b/demo/00-kitchen_floor-nbv/rviz.jpg`) show the spatial layout, trajectory and observation output. The GUI demonstration measured 0.934× real time and sampled 204,220 KiB peak coordinator RSS while isolated headless workers also ran. RSS includes ROS, Python, numerical libraries and temporary allocations in addition to cache and graph storage.

The controlled living-room oblique probes (private archive: `docs/environment-b/probe-table/runtime.json`) found the table target in all 20 aligned captures from two translated viewpoints. A head-on room view missed the marker, despite its modeled visibility. The kitchen probe (private archive: `docs/environment-b/probe-kitchen/runtime.json`) found the kitchen target in all 10 aligned frames from an in-room viewpoint. Together with the hallway sweeps these show a difference between reaching a geometric line of sight and obtaining a positive marker observation. The reference visibility array (private archive: `docs/environment-b/reference-visibility.npz`) contains 448 × 1,136 likelihood entries, including the outside bin. It can be reconstructed by passing `--cache-output /tmp/multiroom-cache.npz` to the geometry audit. Operational search uses the live-camera-calibrated in-memory cache.

The shorter autonomous table demonstration (private archive: `docs/environment-b/demo-table/00-table-nbv/`) is the recommended live example. After one invalid startup window and one valid negative hallway view, NBV selected the living-room view 321, crossed the doorway, and confirmed the target on attempt three at 46.99 simulation seconds. It traveled 3.42 m, reached both requested viewpoints and localized the marked-face center within 3.33 cm. The table GUI run measured 0.904× real time and sampled 199,416 KiB peak coordinator RSS during concurrent headless work. Confirmed RViz screenshot (private archive: `docs/environment-b/demo-table/00-table-nbv/rviz.jpg`) and Gazebo screenshot (private archive: `docs/environment-b/demo-table/00-table-nbv/gazebo.jpg`) show the actual run. Use `target:=kitchen_floor` in the same launch for the longer exploratory case. The display presets expose the selected heading, candidate headings, plan, actual localized trajectory, LiDAR, belief layers and RGB-D views.

The pilot can resume with `--resume` and optionally `--max-new 3` after an interruption. The runner keeps an exclusive lock on the summary stream, checks case order against the frozen protocol and preserves partial traces. The host ended two runner sessions after the bedroom-fixed and kitchen-fixed simulator trials had finished. The runner recovered their terminal state, camera and navigation decisions, truth tracks and ROS graphs. Their runner exit codes and wall durations are left blank.

### Target-present pilot results

| Policy | Confirmed | Median simulation time, all four trials | Median actual travel, all four | Median attempted views | Median distinct rooms entered |
| --- | ---: | ---: | ---: | ---: | ---: |
| Fixed route | 1/4 | 102.06 s | 5.02 m | 16 | 1 |
| Nearest unvisited | 2/4 | 70.73 s | 0.71 m | 14 | 0 |
| NBV | 1/4 | 92.58 s | 2.07 m | 16 | 1 |

Fixed route confirmed the dining target on attempt four from within dining. NBV confirmed the same target on attempt 16 from the bedroom side of the cross-room opening. Nearest confirmed the bedroom and kitchen targets after translating within the hallway, at attempts seven and 12. No policy confirmed the table in this frozen pilot. Select the separately labeled 0.0015-weight demonstration for the successful room-scale table example. No target-present trial had a navigation failure. These four configurations do not establish that any policy is superior. Their route coverage depends on the initial hallway location, candidate density, doorway visibility and the fixed observation budget.

The three absent controls exhausted 16 views without a false confirmation or navigation failure. The [verified pilot CSV](docs/environment-b/verified-pilot.csv) includes every trial's outcome, time, distance, attempts, room visits, per-trial decision latency, goal failures, cancellations and termination reason. The [frozen protocol and raw traces](docs/environment-b/pilot/) were preserved. The pilot audit (private archive: `docs/environment-b/pilot-audit.json`) checked all 15 runs, one simulator clock per run, the shared prior, and graph isolation from simulator poses. It counted 199 valid negatives, 12 invalid windows and four confirmations. The negative audit allows floating-point normalization tolerance. Two zero-likelihood windows differed by 2.8e−17 in outside mass. Invalid windows left entropy unchanged. Across the evaluated path samples, the minimum distance from the ground-truth rover center to an occupied raster cell was about 0.389 m. This is a raster estimate, without a measured physics-contact margin.

The visibility cache took 523 ms median (467–807 ms), and dispatched decision latency was 7.43 ms median over 200 decisions (4.67–168.27 ms). The graph, hypothesis coordinates, belief and cache use 3,302,644 bytes (3.15 MiB) together. The cache itself is 2,035,712 bytes. For comparison, A used about 1.73 MiB for the analogous structures and measured 4.28 ms median decision latency in its Phase 5 benchmark. Nine B headless trials sampled after resource logging was added had median 0.997× real-time factor (0.950–0.999) and 201,824–204,088 KiB sampled peak coordinator RSS. The separate GUI measurements include rendering and concurrent background activity.

Both packages built and all **35 regression tests passed**. The separate launch smoke test (private archive: `docs/environment-b/wrapper-check/`) loaded 1,135 hypotheses and 448 headings and terminated an absent one-view trial normally. The archive comparison (private archive: `docs/environment-b/environment-a-parity.txt`) confirmed identical Environment A geometry arrays, hypotheses, layers and camera pose parameters. The archived original world, maps and experimental files remained byte-identical. See the build and test log (private archive: `docs/environment-b/regression.log`).

### Files and limits

The environment files are `worlds/multiroom_residential.sdf`, `maps/multiroom_collision.{pgm,yaml}`, `maps/multiroom_lidar_slice.{pgm,yaml}`, `config/multiroom_residential.{config,rviz}`, and `launch/multiroom_search.launch.py` under `src/perception_sim`. The shared residential launchers, canonical scene loader, and scenario pose parser gained environment geometry or launch parameters while preserving their A defaults. B scenario metadata lives in `perception_sim/multiroom_scenarios.py`. Its generator, geometry and runtime verification, pilot, trace audit and focused tests are in `test/build_environment_b.py`, `test/audit_multiroom.py`, `test/run_multiroom.py`, `test/audit_multiroom_pilot.py` and `test/test_multiroom.py`. The Phase 4C test helpers gained backward-compatible target bounds, environment selection and resource sampling.

Doorways remain open throughout a trial. Camera likelihood still approximates marker orientation and projected size. A geometric sight line can miss the detector, as in the head-on table probe. A detector can also confirm outside the assumed planning range or across a doorway, as in the NBV dining trial. Current search policies can spend much of a short budget on headings within one region. The pilot covers one apartment and four target-present configurations. Under-sofa, bedside and partially occluded dining presets received geometric checks, with the reported RGB-D checks concentrated on the table and kitchen placements.


## Phase 5.5 adjustment · expanded 14 × 10 m apartment

The default `multiroom_search.launch.py` now selects Environment B14. Pass `environment:=b` for the previous 10 × 8 m variant. Its world, maps, 15-run pilot and demonstrations remain available, as do the original open-plan Environment A and Phase 5 benchmark.

B14 has a 14 × 10 m clear footprint, four rooms, a 1.70 m clear central hallway and six 1.20 m clear openings. Walls are 2.50 m high and 0.15 m thick. Door lintels leave 2.10 m headroom. Four doors access rooms from the hall and two give direct cross-room routes. The revised layout repositions original-scale furniture and adds a living-room rug and bedroom wardrobe. The original rover and mesh scales are retained. The separate elevated Gazebo configuration leaves the collision and sensor-visible wall geometry intact.

The 5 cm collision raster and 2.5 cm LiDAR-height raster were regenerated. The canonical geometry generates 2,014 target hypotheses and 552 reachable observation headings on a 0.85 m lattice. It retains eight headings at each station. The lattice was coarsened from 0.65 m for this layout only. The unchanged utility and Bayesian observation rules still use a cache built from the live camera calibration. A reference cache and geometry audit (private archive: `docs/environment-b14/static/`) checks 72 possible spawn headings for all eight presets and finds zero clear marker rays. All presets passed the collision-box footprint and support checks.

### Launch and reproduce

```bash
cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=193 GZ_PARTITION=b14_live
LIBGL_ALWAYS_SOFTWARE=1 GALLIUM_DRIVER=llvmpipe QT_QPA_PLATFORM=xcb \
  ros2 launch perception_sim multiroom_search.launch.py \
  target:=table travel_weight:=.0008 max_views:=4 sim_seconds:=85.0
```

The default weight remains `0.012`. The example uses `0.0008` to exercise a longer autonomous route in the larger floor plan. An offline ranking check using only canonical geometry and a modeled first negative selected a living-room heading first at that weight. This is an engineering smoke test, separate from the prior paired pilot.

```bash
PYTHONPATH=src/perception_sim python3 src/perception_sim/test/build_multiroom14.py
PYTHONPATH=src/perception_sim python3 src/perception_sim/test/verify_multiroom14.py geometry /tmp/b14-static
ROS_DOMAIN_ID=188 python3 src/perception_sim/test/verify_multiroom14.py run /tmp/b14-tour --tour
```

The new source files are `test/build_multiroom14.py`, `test/verify_multiroom14.py`, `test/test_multiroom14.py`, `worlds/multiroom14_residential.sdf`, `config/multiroom14_residential.{config,rviz}` and `maps/multiroom14_{collision,lidar_slice}.{pgm,yaml}` under `src/perception_sim`. The shared launchers, scenario presets and candidate sampler select the revised geometry and lattice while retaining earlier profiles.

The 0.85 m lattice reduced the expanded-world cache from 1,224 to 552 headings relative to a 0.65 m grid, and from 9,865,440 to 4,449,120 bytes for the 2,015 likelihood columns. It preserves all four room regions. The WSLg smoke run built the cache in 1.30 s and used 7,092,020 bytes for graph, hypothesis, belief and cache arrays combined. It traveled 5.79 m through the living-room doorway, reached both requested views, and confirmed the table target on attempt three after 54.81 simulation seconds. Its target-position error was 2.97 cm. The first two observation events were invalid, so their belief stayed unchanged. The Gazebo (private archive: `docs/environment-b14/search/gazebo.jpg`) and RViz (private archive: `docs/environment-b14/search/rviz.jpg`) captures and search trace (private archive: `docs/environment-b14/search/decisions.jsonl`) show the executed run. This software-rendered check shared the host with a headless verifier and sampled 203,464 KiB peak coordinator RSS and 0.864× simulation real time. Its two dispatched decisions had median latency 110 ms.

The table, kitchen, bedroom and dining hallway tests each used eight realized headings. Across 284 aligned pairs there were zero online target detections while at the spawn. The physical camera check uses the observer's messages as well as synchronized image/depth pairs. The table was detected after entering the living room. Early doorway-tour attempts are retained in `docs/environment-b14/door-tour*`. A dining waypoint was moved away from a chair during preflight, and the evaluator now snapshots its concurrent truth deque to avoid an iteration race.

The final Gazebo doorway tour (private archive: `docs/environment-b14/door-tour-final/verification.json`) reached all nine requested waypoints. Interpolating the native simulator track (private archive: `docs/environment-b14/door-tour-final/truth-track.json`) at the partition planes confirmed crossings through **all six openings**, including both cross-room openings. The tour ran at 0.997× real time. No navigation behavior changed to complete the tour.

In the separate eight-attempt headless smoke test (private archive: `docs/environment-b14/performance/metrics.json`), the default policy reached all seven requested viewpoints, exhausted the absent-target budget, and produced no false confirmation. Median decision latency was 14.97 ms across the seven dispatches, the cache built in 854 ms, sampled peak coordinator RSS was 210,760 KiB and simulation ran at 0.993× real time. The WSLg test's first longer room-bound decision took 203 ms, of which 195 ms was path-cost and route checking. This small timing sample distinguishes short headless decisions from longer GUI route evaluation. It is not a new paired policy benchmark.

Both packages built, the separate launch description loaded and all **37 regression tests passed**. See the regression log (private archive: `docs/environment-b14/regression.log`). The three older environment profiles and their evidence are retained. Environment B14 uses fixed-open doors and the existing approximate marker likelihood; the static occlusion and doorway results apply to this floor plan and rover.

## Environment B14 ground-truth isolation audit

**PASS for the audited launch and operational pipeline.** Five fixed-seed placements gave identical prior, candidate and static cache hashes, identical top-ten scores and first view 314. Live scans differed slightly in three trials, with identical finite masks and zero live residual hits. A kitchen trial recorded a valid negative in the living room and selected a different heading after updating its belief. The absent trial reached its budget with zero measured wheel-odometry velocities and no confirmation. A startup freshness issue invalidated the first observation window in all five runs despite raw negative RGB-D status. Production files and prior results were preserved. [Audit report and raw data](docs/ground-truth-audit/REPORT.md)

## Phase 5.6–5.7 · randomized targets and unknown clutter

Previous source and data were archived before modifying the coordinator. The current readiness barrier warms the visibility cache and waits for fresh navigation, pose and RGB-D status. Invalid observation windows can retry in place twice with wall-clock limits. A normal headless startup collected eight valid negative frames in its first window, while the missing-observer control finished with zero attempts and unchanged entropy.

B14 now accepts independent target and clutter seeds with 0, 3, 7 or 12 additional floor obstacles. Trial placement is confined to the generated simulator SDF and the evaluator. The original collision map, localization slice, target hypotheses and visibility cache remain canonical. The randomized counterfactual audit recorded identical prior, candidate and cache hashes in all three runs. Room and difficulty labels stay in the evaluation manifest.

The pilot retained the 0.0008 NBV weight for multi-room evaluation because the development score replay at 0.012 strongly favored nearby hallway views. The fixed baseline now offers a target-independent serpentine sweep with one heading per station before repeat headings. The original fixed order and earlier environment profiles remain available. The frozen primary protocol uses 16 attempts and 130 simulation seconds, with the first of five pre-generated replicates at each of the four levels registered for the balanced runtime subset. [Technical report and commands](docs/phase56/REPORT.md) · [Frozen manifest](docs/phase56/heldout/manifest.json)

The live-scoring doorway check prevented repeated infeasible dispatches after one safety stop, but its conservative margin eliminated all remaining candidates. The navigator still plans on the static raster and can stop on obstacles that the live graph cannot route around. This phase uses short-lived scan evidence, with no persistent 3D occupancy reconstruction.

The frozen held-out subset finished 12/12 runs across all four clutter levels. Fixed coverage confirmed 1/4, nearest 0/4 and Bayesian NBV 1/4. Fixed and NBV each confirmed a different target. All 12 startup windows were valid negatives. The median real-time factor was 0.999×, median per-trial median decision latency 17.2 ms and peak sampled coordinator RSS 220,036 KiB. The manifest contains the 48 remaining unrun trials. Separate controls saw no false confirmations on absence, and the live hallway fixture changed the chosen destination from living-room view 314 to hallway view 240. The cluttered Bayesian pair changed subsequent viewpoints without improving success. Both packages built and 41 tests passed. [Results, figures and demonstration instructions](docs/phase56/REPORT.md)

## Phase 5.8 · search efficiency and recovery development

The Phase 5.6–5.7 source and evidence were archived, with all 467 existing phase artifacts verified byte-identical. The previous held-out benchmark remains exploratory, and its 48 unrun cases were not launched or used for tuning.

The blocked-doorway root cause was an invalid start cell in the inflated live planning representation. The rover had already stopped at about 0.36 m from the closest measured return, inside the 0.49 m planning margin. This yielded 551 infinite costs before connectivity was checked. Gazebo contact telemetry reported only support contacts. Optional `live_navigation:=true` permits a bounded outward start connector with physical clearance checks, uses a shared live A* route overlay, and retains the unchanged scan emergency stop. After the persistent fixture stopped the rover once, the search coordinator resumed and reached four hallway viewpoints. A separately resubmitted navigation goal detoured 15.05 m through the kitchen and reached the living room with the doorway still blocked. The temporary fixture test resumed observations in the living room, and the no-safe-egress case stopped without motion. Randomized isolation and absence controls passed in the tested conditions.

Development coverage reconstruction shows that nearest spent 12 windows at two lattice stations, while the fixed sweep still repeated hallway visibility across eight stations. NBV's cluttered pilot had relatively little overlap despite revisiting headings. The 0.85 m lattice, Bayesian update, detector likelihood and 0.0008 weight were retained. [Phase 5.8 report, source and raw evidence](docs/phase58/REPORT.md)

The development budget study confirmed 1/4 targets by 130 and 240 s and 2/4 by 360 s. Median unique hypotheses covered grew from 340 to 564 to 834. A late dining confirmation occurred at 351.12 s. The two missed runs had no unobstructed in-frame marker-center rays from settled observation poses in the evaluator model. For the formal protocol, 360 simulation seconds and 48 attempts are recommended, with the common 125 s per-goal timeout and shared live navigation. Forty-three regression tests passed. The independent 60-run manifest is frozen, and launching it remains a separate decision. [Development and freeze evidence](docs/phase58/REPORT.md) · [Independent manifest](docs/phase58/formal-manifest.json)

## Opportunistic RGB-D detection during navigation

The observer already published capture-stamped detections in motion. The baseline coordinator buffered them and adjudicated only after reaching the planned viewpoint. The shared Fixed, Nearest, and NBV coordinator now accepts a fresh, consistent positive pair during navigation, issues a goal-scoped stop, and verifies using new settled frames. Failed verification replans without changing belief. Deliberate negative observations and Bayesian updates retain their existing behavior. The historical workflow remains available with `opportunistic_detection:=false`.

In the Test 3 reproduction, stop-and-observe confirmed at Decision 24 after 337.10 simulation seconds. The opportunistic release first stopped and replanned after an unconfirmed verification, then confirmed at Decision 23 after 328.89 simulation seconds without waiting for the selected waypoint. The successful interruption request followed its first qualifying frame by 0.436 s. Release controls rejected a single false frame, resumed after failed verification, and ignored a delayed cancellation for the old goal. Both packages built and 45 tests passed. Previous results and formal manifests were preserved. [Audit, reproduction and separate traces](docs/opportunistic/REPORT.md)

## Adaptive LiDAR path replanning and viewpoint reselection

The shared navigator now executes a bounded same-goal replan after stopping on an unexpected obstacle. It retains confirmed scan residuals through short dropouts, clears them with two fresh free-space scans and can use a short, signed-safe reverse departure from inside the inflated margin. The coordinator still chooses a different viewpoint on terminal route failure. Live-only scoring remains separately switchable from navigation safety and recovery.

All three clear runs reached view 314. All three partial-obstruction runs reached 314 via a 14.81–14.86 m kitchen detour. All three occupied-endpoint runs rejected 314 and reached 323. No fixture contact was measured. Removing the temporary gate during braking restored the original doorway. A paired scoring control differed after the detour (live 312, static 319), and a supplemental hallway fixture changed the initial destination (live 240, static 314). Source audit, repeatability commands, figures, event timelines, physical measurements and the extra GUI failure are recorded in the report. Earlier results were preserved. [Adaptive replanning report](docs/adaptive/REPORT.md)

## Persistent RViz replan history

The B14 display retains an immutable orange P0 static plan, older purple dashed LiDAR replans, and the latest valid green LiDAR replan across normal goals and completion. The current route and executed trajectory stay independently toggleable. The default visible history is five older plans. The navigator's JSONL retains every actual plan and failed attempt, and the coordinator labels obstacle-driven viewpoint reselection separately. The explicit history reset clears those display layers while preserving the audit log. [Implementation and GUI verification](docs/plan-history/REPORT.md)

The plan-history safety audit instrumented the exact GUI scenario with native obstacle presence, physical contacts and independent velocity telemetry. Three repeats produced zero fixture contacts, 18.6 cm or more of conservative fixture clearance while the cartons existed, and successful sequential replans. A persistent single fixture prompted a same-goal detour with 6.6 cm minimum fixture clearance. A fully blocked endpoint triggered reselection with no fixture contact. The observed traversal through the old carton location occurred after simulator-confirmed removal. No production algorithm change was made. [Safety audit and exact reproduction](docs/plan-safety/REPORT.md)

The full B14 presentation trial uses randomized target seed 477 and persistent level-3 clutter seed 280. With RViz open and Gazebo headless, the robot rejected one blocked viewpoint, executed one valid in-motion LiDAR replan, and confirmed the target after 191.958 simulation seconds with zero non-floor rover contacts. The original and latest plans remained visible at completion. This seed was screened for presentation, and recovery details varied across replays. [Reproduction command, GUI checks and raw logs](docs/autonomous-demo/REPORT.md)

## Public release preparation

This history is abridged alongside the selected public evidence. The private freeze archive retains original paths and all experimental artifacts. For the staged candidate use the [installation](docs/INSTALL.md), [technical guide](docs/TECHNICAL_GUIDE.md), [experiment protocols](docs/EXPERIMENTS.md), and [release notes](RELEASE_NOTES.md).

## Final frozen B14 benchmark

All 60 registered runs completed in 66 minutes 21 seconds with four isolated headless workers. The 20 original scenarios and paired seeds were preserved. The frozen run used 48 viewpoints, 300 simulation seconds and identical live navigation, recovery and opportunistic confirmation for all policies. Observed success was 45% Fixed, 5% Nearest and 60% Bayesian NBV. NBV vs Fixed had three discordant pairs with exact p = 0.25. At clutter level 3 the two tied at 2/5. Zero non-floor contacts were recorded across all 60 audited trials. Historical 130-second results and the screened demo remain separate. [Manifest and reproduction](docs/benchmarks/b14-frozen-300s/PROTOCOL.md) · [Final quantitative report](docs/benchmarks/b14-frozen-300s/REPORT.md)
