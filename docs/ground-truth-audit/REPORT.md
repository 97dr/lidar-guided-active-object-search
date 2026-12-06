# Phase 5.5 target ground-truth isolation audit

The 14 × 10 m implementation and its existing results were retained. The audit adds an evaluator and optional profiler, with no changes to the coordinator, navigator, observer, launch configuration, environment, search parameters, or previous results. [Production file hashes](production.sha256) record the audited executables.

## Operational data flow and source evidence

| Interface | Source and finding |
| --- | --- |
| Scenario argument and temporary world | [multiroom_search.launch.py](../../src/perception_sim/launch/multiroom_search.launch.py) forwards launch arguments. [residential_active_search.launch.py](../../src/perception_sim/launch/residential_active_search.launch.py) passes `target` to the navigation/simulator include, while its coordinator parameter dictionary carries canonical world/map paths and search settings. [residential_navigation.launch.py](../../src/perception_sim/launch/residential_navigation.launch.py), `configure`, selects `TARGETS_14` and writes a temporary `apartment.sdf` for Gazebo. The navigator receives the same map and robot start pose for all cases. |
| Ground-truth coordinates and static priors | [residential_target.py](../../src/perception_sim/perception_sim/residential_target.py), `generate`, appends the marker-equipped remote as a model to the temporary world. [build_multiroom14.py](../../src/perception_sim/test/build_multiroom14.py) and [build_environment_b.py](../../src/perception_sim/test/build_environment_b.py), `build` and `maps`, generate the canonical apartment and rasterize its static box geometry before adding any target. [search_geometry.py](../../src/perception_sim/perception_sim/search_geometry.py), `Scene.load`, rejects a generated world with the remote model. The five trial SDFs are identical after removing the remote model, verified by [canonical XML checksums](world-isolation.json). |
| Native Gazebo poses, odometry and TF | [bridge.yaml](../../src/perception_sim/config/bridge.yaml) and [rgbd_bridge.yaml](../../src/perception_sim/config/rgbd_bridge.yaml) bridge clock, sensor streams, robot odometry, TF and velocity commands. They do not bridge the Gazebo scene's full-pose topics. In [multiroom14_residential.sdf](../../src/perception_sim/worlds/multiroom14_residential.sdf), the rover’s DiffDrive plugin owns its `/odom` and `/tf` topics. [residential_navigator](../../src/perception_sim/scripts/residential_navigator), `receive_odom` and `localize`, use rover odometry and measured LiDAR scans, plus the known initial robot pose and static LiDAR slice. |
| Target observation | [target_observer](../../src/perception_sim/scripts/target_observer), `observe` and `check_pending`, classify synchronized RGB, then back-project from registered depth and transform into odom at image capture time. [target_detection.py](../../src/perception_sim/perception_sim/target_detection.py) implements the image color-mark and depth calculations. The coordinator consumes `/target/status` and `/target/position` as sensor outputs. It uses a transformed candidate point only with a matching detected-frame stamp, and applies `observation_event` consistency rules. |
| Priors, candidates and cache | [viewpoint_search.py](../../src/perception_sim/perception_sim/viewpoint_search.py), `TargetBelief.__init__` and `Candidates.sample`, distribute prior over all hypotheses and sample reachable geometry on an evenly spaced lattice. All candidate positions have eight fixed headings. [residential_active_search](../../src/perception_sim/scripts/residential_active_search), `ensure_visibility`, stacks `DetectionModel.likelihood` using canonical geometry and the intrinsics on `/rgbd/camera_info`. The cache includes geometry of furniture surfaces in every room. |
| Live geometry and navigation goals | [residential_active_search](../../src/perception_sim/scripts/residential_active_search), `update_scan_evidence`, `record_observation` and `choose`, use timestamped scan endpoints and measured pose, sensor updates, cached visibility and travel cost. The goal published to `/navigation/goal` comes from the chosen lattice row. [residential_navigator](../../src/perception_sim/scripts/residential_navigator), `receive_goal`, plans A* from the localized base pose to that goal and publishes `/navigation/path`. Cancellation is a Trigger service. |
| Files, process environments and evaluation | The operational programs read the geometry and two map priors selected by the **environment** argument. The candidate/cache code has no evaluation-file or target-environment-variable reads. The coordinator’s decision-log filename is write-only in search. The launch environment sets Gazebo resource paths and transport isolation. Only evaluator scripts consume scenario labels, target coordinates, simulator truth tracks or benchmark files. Runtime configuration and graph dumps are stored per fixed-seed counterfactual. |

### Key excerpts

[residential_target.py](../../src/perception_sim/perception_sim/residential_target.py), `generate`:

```python
remote = ET.parse(model).getroot().find('model')
ET.SubElement(remote, 'pose').text = ' '.join(map(str, pose(placement, yaw, presets, bounds=bounds)))
# ... optional marker appearance ...
scene.append(remote)
```

[search_geometry.py](../../src/perception_sim/perception_sim/search_geometry.py), `Scene.load`:

```python
if world.find("model[@name='television_remote']") is not None:
    raise ValueError('Trial target geometry must not enter the search prior')
```

[viewpoint_search.py](../../src/perception_sim/perception_sim/viewpoint_search.py), `TargetBelief.__init__`:

```python
self.mass = np.r_[np.full(len(hypotheses), (1. - outside_prior) / len(hypotheses)),
                  outside_prior]
```

[residential_active_search](../../src/perception_sim/scripts/residential_active_search), `choose`:

```python
probabilities = np.einsum('ij,j->i', q, self.belief.mass)
rotation_m = self.turn_equivalent * np.abs(wrap(self.candidates.poses[:, 2] - self.pose[2]))
costs = travel + rotation_m if self.policy == 'nbv' else travel
ordered, utility = rank_choices(self.policy, self.candidates, costs, probabilities,
                                self.weight, self.pose[2])
```

The executable first filters unreachable candidates and guards the exact A* path using live evidence. It then publishes the pose of the first valid ranked candidate. `rank_choices` computes `probabilities - weight * costs`, with deterministic turn and index tie-breaking.

## The observed coffee-table decision

The original Phase 5.5 run (private archive: `../environment-b14/search/decisions.jsonl`) began at map pose approximately `(-0.095, 0, 0 rad)`. The first observation event was invalid. There was no positive detection or belief update before the first route. The prior put 0.85 on 2,014 uniformly weighted physical hypotheses and 0.15 on outside/absent. With the demonstration weight `0.0008`, the selected generic lattice pose was **314 at (−4.225, 2.025 m, +90°)**. The table/remote are farther north. The first route was to a view facing a group of hypotheses.

Reconstruction used the original logged pose, camera intrinsics, pre-observation prior and the canonical map. The best utility for each region was:

| Region | View | Expected detection | FOV + LOS hypotheses | With nonzero likelihood | Prior mass with nonzero likelihood | Grid path (m) | Turn equivalent (m) | Penalty | Utility |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| Living | 314 | .01017005 | 79 | 57 | .02405660 | 5.31895 | .31416 | .00450649 | **.00566356** |
| Hallway | 208 | .00608608 | 141 | 39 | .01645978 | .86332 | .00000 | .00069065 | .00539543 |
| Kitchen | 290 | .00734742 | 123 | 54 | .02279047 | 4.32286 | .31416 | .00370961 | .00363780 |
| Bedroom | 96 | .00733469 | 166 | 55 | .02321251 | 6.98108 | .00000 | .00558487 | .00174982 |
| Dining | 148 | .00736034 | 178 | 53 | .02236842 | 7.86636 | .62832 | .00679574 | .00056460 |

The chosen view scored 0.01017005 minus `0.0008 × (5.31895 + 0.31416)`, matching the original log. Several alternatives have more geometric rays, but the model discounts long and poorly resolved views. The room grouping above is evaluation-only. The planner scores the shared lattice without target or room labels.

Of the 57 hypotheses with nonzero likelihood, 45 were on the floor and 12 on the coffee table. Their expected detection contributions were .006248 and .003922, respectively. View 323 was the runner-up at utility .00564525.

## Fixed-seed counterfactuals

Each run used Gazebo seed 23, a map start of approximately (−0.100, 0 m, 0°), the same apartment priors, a 100 s simulation deadline, three attempts including the first window, lambda .0008, and live LiDAR constraints. The evaluator waited for navigation readiness and at least five raw negative messages before issuing Start.

| Hidden placement | Raw negative frames before first dispatch | Scan RMS versus table (m) | First view | Expected detection | Grid path (m) | Utility | Final outcome |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | --- |
| Coffee table | 12 | 0 | 314 | .01017005 | 5.31525 | .00566652 | Confirmed |
| Bedroom floor | 11 | .01433 | 314 | .01017005 | 5.31525 | .00566652 | Viewpoint budget |
| Kitchen floor | 12 | .01409 | 314 | .01017005 | 5.31525 | .00566652 | Viewpoint budget |
| Dining | 15 | .01513 | 314 | .01017005 | 5.31525 | .00566652 | Viewpoint budget |
| Absent | 14 | 0 | 314 | .01017005 | 5.31525 | .00566652 | Viewpoint budget |

All five selected (−4.225, 2.025 m, +90°) and had identical top-ten score rows, identical finite scan masks and zero live residual hits. The largest raw scan difference was 0.052 m on one ray. The differences are consistent with separately sampled scans and the configured 0.01 m Gaussian range noise. Published first paths shared the vertices (−3.075, 0.375), (−3.375, 0.575), (−3.775, 1.375), (−4.225, 2.025), in meters. The initial vertex varied by up to 5 mm with the newer pose at dispatch. The table run's simplified published path measured 5.044 m. Utility used the grid cost shown above.

| Matched input | SHA-256 |
| --- | --- |
| Initial belief and belief at first score | c3f9a512569e00417bd3d376a86261f4fe6b057301f5ae4bb19cc2b4d3e976fb |
| 552 candidate poses | 86390b372272846bdd0d5ff4faceaaa22bffb09394005c7eb495ae00d868a9b7 |
| Static likelihood cache | c8c2def7825d8978b60136cb0c9257549f2ecc012f3d3dc2d5f0675bdc539659 |

Replay called production ActiveSearch.choose five times on frozen inputs from run 00 with ROS I/O stubbed. Changing the label and target pose in the evaluator's outer loop, including absence, produced view 314 and utility .005666517177633368 each time. Live runs, runtime graph evidence and source review complement the replay.

## Autonomous search and startup limitation

With the target hidden in the kitchen, the robot reached living-room view 314 and collected nine negative frames in a valid window. Entropy fell from 6.889405 to 6.876269 nats. Independent recomputation of the normalized negative-observation update exactly matched the saved posterior. At the new robot pose, the previous belief would have ranked view 323 first. The updated belief selected view 319, a different heading at the same lattice position. The robot reached it and recorded another valid negative, reducing entropy to 6.867630 nats. The budget expired before a kitchen visit. [Kitchen decisions](seeded/run-02/decisions.jsonl)

The absent trial also reached 314 and 319 and recorded valid negatives at both. It stopped at its viewpoint budget after 47.734 simulation seconds with no confirmation, navigation ready and sampled wheel odometry at 0 m/s and 0 rad/s. [Absent decisions](seeded/run-04/decisions.jsonl) · [Terminal measurements](seeded/run-04/observed.json)

The coordinator marked all five startup windows invalid before collecting adjudicated frames, even though the raw observer published negatives. Visibility cache construction runs synchronously. The profiled invalid events had pose or navigation sample ages of 0.77–1.08 s, beyond the readiness freshness limits. This startup issue consumed an attempt without changing the prior. It was left as observed.

## Verdict and reproducibility

**PASS for target ground-truth isolation in the audited B14 pipeline.** The audit covers the specified placements, initial pose and launch configuration. The home layout, uniform hypothesis prior and modeled visibility explain the decision. This test does not establish detection reliability across all placements or policy performance.

- [Initial comparison and paths](initial-viewpoints.csv) · [Top ten for each scenario](top10.csv) · [Replay and full checksums](comparison.json)
- [Fixed-seed raw captures](seeded/) contain all candidate scores, original scans and likelihood arrays, actual paths, ROS graph and parameters, and Bayesian traces. [Preliminary captures](counterfactuals/) are separate.
- [Capture runner](../../src/perception_sim/test/audit_leakage.py) · [Trace hook](../../src/perception_sim/test/leakage_audit_hook/sitecustomize.py) · [Reducer and replay](../../src/perception_sim/test/replay_leakage_audit.py)

From the workspace root, source /opt/ros/jazzy/setup.bash and install/setup.bash. Collect with `python3 src/perception_sim/test/audit_leakage.py docs/ground-truth-audit-repeat/seeded --seed 23`. Replay with `PYTHONPATH=src/perception_sim:src/perception_sim/test OPENBLAS_NUM_THREADS=1 python3 src/perception_sim/test/replay_leakage_audit.py docs/ground-truth-audit-repeat`. The reducer reads the preserved historical decision trace from the sibling environment-b14 results directory.

The existing regression suite passed 37/37 in 4.39 s. The SHA-256 check passed for the production coordinator, navigator and observer.
