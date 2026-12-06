# Residential object search · engineering guide

The rover uses live 2D LiDAR for localization, controller safety and candidate evaluation. RGB-D provides the semantic observation. The planning problem is to choose a safe observation pose that tests high-probability target locations at acceptable travel cost.

```mermaid
flowchart LR
  G[Gazebo and ROS bridges] -->|scan and odometry| N[Navigator and scan matcher]
  G -->|synchronized RGB depth and calibration| O[RGB-D observer]
  G -->|scan clock camera calibration| S[Search coordinator]
  N -->|localized pose status and TF| S
  O -->|stamped target estimate and observation state| S
  M[Static collision and sensor priors] --> N
  M --> S
  S -->|map-frame goal or cancellation| N
  N -->|velocity commands| G
  S -->|status and decision markers| V[Dashboard and RViz]
  N -->|paths and estimated trajectory| V
  O -->|annotated RGB| V
```

## Source map

Paths below are relative to this workspace. The residential launch reuses the Phase 4A navigator, enhanced apartment and Phase 3 RGB-D observer.

| Subsystem | Entry point | Inputs and outputs | Assumptions and limits |
| --- | --- | --- | --- |
| Simulation and bridge | [residential.launch.py](../../src/perception_sim/launch/residential.launch.py), [residential_navigation.launch.py](../../src/perception_sim/launch/residential_navigation.launch.py), [residential_active_search.launch.py](../../src/perception_sim/launch/residential_active_search.launch.py) | Generates a temporary trial world from the enhanced static SDF. Bridges `/clock`, `/odom`, `/scan`, aligned RGB-D, Gazebo TF and velocity commands. Publishes sensor extrinsics. | World and map are registered. Native dynamic poses are used by evaluation only. |
| LiDAR localization | [residential_navigator](../../src/perception_sim/scripts/residential_navigator) `Navigator.localize`, [scan_localization.py](../../src/perception_sim/perception_sim/scan_localization.py) `ScanMatcher.match` | Interpolates wheel odometry at scan time. Searches bounded XY and yaw offsets over a distance field made from scan-height occupied edges. Publishes `/navigation/localized_pose` and `map → odom`. | Needs known spawn approximately correct, time-aligned odometry and useful returns in at least three angular sectors. A poor geometric match is rejected. Symmetry, occlusion and drift outside the search neighborhood can interrupt localization. |
| Occupancy and motion | [navigation.py](../../src/perception_sim/perception_sim/navigation.py) `Grid.load`, `Planner.plan`, `Follower.command`, `stopping_clear`; [residential_navigator](../../src/perception_sim/scripts/residential_navigator) `Navigator.tick` | Runs A* over a 5 cm static collision grid with a 0.39 m planning clearance and corner checks. Consumes `/navigation/goal`. Publishes paths, the localized trajectory, navigation status and the only motion command, `/cmd_vel`. | Unknown cells are blocked. The 0.35 m tracking guard and scan-based stopping envelope remain active in every policy and ablation. A single LiDAR plane misses some overhead and below-beam geometry. |
| RGB-D observation | [target_observer](../../src/perception_sim/scripts/target_observer) `TargetObserver.observe` and `check_pending`; [target_detection.py](../../src/perception_sim/perception_sim/target_detection.py) `ColorMarkerDetector.detect`, `back_project` | Exact-time synchronizes RGB, 32-bit float depth and intrinsics. Classifies paired color patches and robustly estimates range from masked pixels. Projects through pinhole calibration and transforms the point from the camera optical frame to odom at capture time. Publishes `/target/status`, `/target/position`, and annotated RGB. | Simulation uses a marked remote. Grazing angles, pixel quantization, foreground depth and missing transforms can invalidate or suppress a detection. Confidence is a detector score. |
| Static hypotheses and visibility | [search_geometry.py](../../src/perception_sim/perception_sim/search_geometry.py) `Scene.load`, `Scene.camera_at`, `segment_blocked`, `DetectionModel.likelihood` | Builds 729 support points from canonical collision boxes and sampled furniture heights. Models pinhole FOV, projected size, ray-to-box visibility and range reliability for 336 observation headings. | Geometry is conservative. Pose and orientation uncertainty are not integrated per hypothesis. The 2.4 m model cutoff is a planning assumption. Measurements sometimes succeed beyond it. |
| Belief and selection | [viewpoint_search.py](../../src/perception_sim/perception_sim/viewpoint_search.py) `TargetBelief.update`, `observation_event`, `Candidates.sample`, `TravelField.costs`, `rank_choices`; [residential_active_search](../../src/perception_sim/scripts/residential_active_search) `record_observation`, `choose`, `tick` | Starts with 0.85 mass distributed over support points and 0.15 in an absent/outside bin. Updates once per settled observation window, ranks reachable views and checks the selected static A* route. Logs values, timings and outcomes. | A finite view budget trades coverage for response time. Consecutive headings can observe overlapping space. Failure to confirm is eligible to exhaust the budget. |
| Live LiDAR scoring | [viewpoint_search.py](../../src/perception_sim/perception_sim/viewpoint_search.py) `ScanEvidence`, `TravelField.walkable`, `path_clear`, `live_visibility`, `fresh_recovery_scan` | Works on fresh map-frame residual scan hits. Corroborates unexpected returns over captures, masks cells by clearance and suppresses camera rays crossing small LiDAR-height patches. | Temporary evidence can reject every start connector. Optional recovery waits for two fresh transformed scans and performs one bounded repeat with the same guard. No motion is issued while waiting. |
| Operator and evaluation | [demo_dashboard.py](../../src/perception_sim/perception_sim/demo_dashboard.py) `Dashboard`; [run_phase5.py](../../src/perception_sim/test/run_phase5.py), [run_phase4c.py](../../src/perception_sim/test/run_phase4c.py), [report_phase5.py](../../src/perception_sim/test/report_phase5.py) | Operator calls start/cancel, reads `/active_search/status`, and starts fresh simulator processes. Evaluator uses native truth to measure travel and assesses target position error against configured marker locations. | Target selection reaches only scenario generation. The coordinator consumes camera target estimates and canonical geometry, with no simulator target pose subscription or argument. |

## Frame and decision conventions

TF joins map, odom, base, LiDAR and camera optical frames. The navigator estimates the first transform from scan matching and wheel interpolation. Gazebo supplies odom-to-base. The launch provides base-to-sensor transforms. The observer reports stamped odom points. The coordinator converts those into map and applies the scene's base-height convention for comparison with physical support heights. A confirmed RViz marker applies the inverse height offset for planar-map visualization.

The model uses `q_i(v) = peak × LOS × size × range` after clipping the FOV. Finite range and occlusion checks happen before camera-likelihood weighting. The geometry cache stores 336 × 730 float32 values, about 0.94 MiB. One graph traversal produces costs to all spatial candidates. A continuous robot pose attaches through checked short links, and shortlisted paths receive an exact A* and live-clearance test. New residual hit evidence can change the graph and per-view ray tests, which accounts for higher ablation latency.

A valid negative multiplies each prior mass by `1 − q_i(v)` and normalizes. At least three distinct negative frame timestamps spanning 0.20 seconds are needed. Invalid or unavailable windows leave the prior intact. Two spatially consistent, capture-stamped detections of confidence at least 0.35, separated by at least 0.18 s, are required for confirmation. The resulting position uses a Gaussian likelihood over the support points. It may contradict the conservative predicted visibility.

NBV maximizes `Σ b_i q_i(v) − λ C(v)`. At λ = 0.012 per equivalent metre, a one-metre travel increase must earn 0.012 more expected detection probability. Cost includes shortest obstacle-aware grid distance and a 0.20 m/radian heading penalty. Nearest omits belief in ranking. Fixed route follows the same candidate set in prescribed order. All policies share sensing, belief updates, motion and stopping conditions. Expected detection and posterior entropy measure different properties. The decision objective uses expected detection.

The static-scoring control leaves the live LiDAR localization, motion stopping gate and past observation processing active. It omits live masking of prospective routes and visibility. The optional recovery leaves the same motion authority with the navigator. A persistent near-start obstacle can still terminate as `no_reachable_view`.

## Engineering trade-offs

A known apartment makes local likelihood-field matching suitable without mapping a new world. An occupancy grid and A* give auditable collision constraints on a differential-drive platform. Continuous trajectory optimization could capture finer turns and paths at additional implementation and solver cost. Geometry caching and one multi-goal graph traversal amortize the work of comparing hundreds of views. Denser 3D geometry could resolve sofa openings and furniture edges more accurately, but would cost more memory and calibration effort. A learned search policy could couple motion and perception, but would require data, safety validation and instrumentation to explain its choices. This project keeps geometry, semantic observation, belief, ranking and controller safety separately testable.

## How to present the result

Start with the apartment, rover and planned observation pose. Point out the LiDAR returns and the difference between the orange next heading, blue traveled trajectory and camera frustum. Let a valid miss change the heatmap. When the target is confirmed, show the pink map estimate and the annotated RGB frame. Switch to the obstacle comparison and explain how corroborated residual returns changed the selected heading while the same collision safety stayed enabled. Close with the paired outcomes and the long-range detection limitation. Keep the saved runs labeled as recordings or captures.

## Phase 5 file inventory

| Change | Files |
| --- | --- |
| Operator application and presentation preset | `src/perception_sim/perception_sim/demo_dashboard.py`, `src/perception_sim/config/residential_demo.rviz` |
| Runtime additions | `src/perception_sim/launch/residential_active_search.launch.py`, `src/perception_sim/scripts/residential_active_search`, `src/perception_sim/perception_sim/viewpoint_search.py` |
| Experiment runners and fixtures | `src/perception_sim/test/run_phase5.py`, `src/perception_sim/test/phase5_gate.py`; extended `run_phase4c.py` and `check_active_search.py` in the same directory |
| Validation and evidence | `src/perception_sim/test/audit_phase5.py`, `test_phase5.py`, `check_phase5_dashboard.py`, `report_phase5.py`, `phase5_capture.py` |
| Documentation and results | `PROJECT_CONTEXT.md`, `README.md`, `docs/phase5`, and the Phase 4C source archive under `backups` |
