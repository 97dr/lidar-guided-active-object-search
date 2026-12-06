# Adaptive LiDAR replanning and viewpoint reselection

## Pipeline audit

| Step | Implementation and interface |
| --- | --- |
| Scan and localization | `residential_navigator.Navigator.receive_scan` accepts the measured `/scan` in `lidar_link`. `localize` brackets the scan with odometry and aligns it to the canonical LiDAR-height slice. It publishes `/navigation/localized_pose` and maintains the map-to-odom transform. The coordinator's `update_scan_evidence` independently transforms capture-stamped scans using TF. |
| Unexpected obstacles | `viewpoint_search.ScanEvidence.extra_returns` rejects scan endpoints within 0.17 m of the prior and requires adjacent support. `confirmed` associates returns over two scans and downsamples them. The release navigator retains the last relevant confirmed returns while stopped. `lidar_clears_hits` requires two fresh scans with rays going beyond a remembered surface before clearing it. Missing scans or occlusion alone do not clear it. |
| Local planning representation | `navigation.LiveRoutes` overlays inflated scan residuals on a copy of the navigability raster. `connectors` supports a short monotonic egress from inside the extra planning margin. `LiveRoutes.plan` uses this overlay for A*. Neither the canonical navigation map nor the localization map is written. |
| Same-goal recovery | `Navigator.tick` applies the existing raw-scan `stopping_clear` check before driving on `/cmd_vel`. In the old implementation this ended the goal with a failure, even if an alternate route existed. In the release it transitions from `navigating` to `replanning`, stops, waits for measured settling, and attempts a new path to the same pose. `recover_path` publishes `/navigation/path` while retaining the goal ID. A short reverse connector can move away before a large turn. It uses the same signed, swept-footprint safety check. |
| Viewpoint recovery | `ActiveSearch.tick` receives terminal failure through `/navigation/status`, closes the observation as unavailable and transitions back to `choosing`. `choose` uses `TravelField.costs`, the visibility cache and utility to issue a new `/navigation/goal`. The dispatched viewpoint stays ineligible. This existed before the same-goal addition. A bounded local replan failure now feeds that same high-level recovery. |
| Belief update | `ActiveSearch.record_observation` calls `live_visibility` for settled captures even in the static-scoring arm. The measured slice suppresses detection likelihood for modeled rays through a live patch. The regression test verifies that a valid negative reduces the odds of a clear hypothesis and leaves the occluded hypothesis's odds relative to absence unchanged. Path failure produces no negative evidence. |
| Evaluation separation | The canonical world and map paths remain unchanged. `test/phase5_gate.py` inserts the test box through Gazebo after the navigator publishes its first path, with no pose or obstacle parameters passed to navigation or search. Native Gazebo pose and contact topics are used by the evaluator only. |

The old behavior reported in the manual test was possible. A live residual could exist while the follower still tracked the old path. Only the raw stopping envelope aborted the goal. During preliminary testing, residuals also briefly dropped out while stopped, allowing a redundant replan toward the same blockage. The release fixes the dropout and performs a bounded same-goal retry. A persistent obstacle can still stop the rover again if scan coverage or a locally feasible connector is insufficient. A detected but distant obstacle does not cause immediate braking. The stopping envelope sets the point at which the rover pauses and replans.

## Controlled setups

All A/B/C trials start from the default B14 spawn with the `bedroom_floor` target, NBV, weight 0.0008, a three-view cap, and identical localization, navigation safety, live route recovery, sensing and opportunistic detection. Seeds 31–33 control Gazebo physics. The evaluator starts scenarios B and C via the search service and inserts the fixture after the active path dispatch. The first viewpoint is determined by normal NBV scoring.

- A omits the fixture.
- B blocks the direct west doorway with a 1.05 × 0.45 × 0.62 m carton. A route remains through the kitchen and the north cross-room opening.
- C places a 0.55 × 0.42 × 0.62 m carton over viewpoint 314's center at (−4.225, 2.025) m. Occupation of the required endpoint makes all entrances irrelevant for that pose.
- The temporary control removes B's carton after the navigator reports a settled stop.
- The supplemental hallway ablation repeats the earlier small fixture near the rover during the initial observation only. It isolates how live evidence changes the first viewpoint choice. It is separate from the after-dispatch A/B/C cases.

The ablation changes only `live_constraints` in the coordinator. Both arms retain `live_navigation`, scan matching, emergency stop, bounded same-goal replanning and live occlusion shielding in negative observations.

## Visualization and reproduction

The B14 RViz preset exposes dashed orange original path, green updated route, blue estimated trajectory, cyan scan, red measured residuals, original/rejected/new viewpoints and event-driven text as independent displays. The previous path remains for 60 seconds after the stop. The temporary obstacle marker shows measured residuals. The figures label the evaluator fixture separately. GUI capture runs in a separate process so an X11 screenshot failure cannot stop the trial.

```bash
cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select perception_sim active_lidar_search
source install/setup.bash
export ROS_LOG_DIR=/tmp/adaptive-ros PYTHONNOUSERSITE=1 OPENBLAS_NUM_THREADS=1
export LIBGL_ALWAYS_SOFTWARE=1 GALLIUM_DRIVER=llvmpipe QT_QPA_PLATFORM=xcb
python3 src/perception_sim/test/run_adaptive.py /tmp/adaptive-a --scenario a --seed 31 --domain 141 --gui
python3 src/perception_sim/test/run_adaptive.py /tmp/adaptive-b --scenario b --seed 31 --domain 142 --gui
python3 src/perception_sim/test/run_adaptive.py /tmp/adaptive-c --scenario c --seed 31 --domain 143 --gui
```

For headless runs omit `--gui`. To match the scoring ablation, add `--scoring static` while preserving the scenario and seed. For manual placement, launch B14 with `live_navigation:=true live_constraints:=true recover_live:=true`. In a second terminal with the same `GZ_PARTITION`, insert an obstacle only after observing the route and verify the location is clear of the rover:

```bash
gz service -s /world/residential/create --reqtype gz.msgs.EntityFactory \
  --reptype gz.msgs.Boolean --timeout 3000 --req \
  'sdf: "<sdf version=\"1.9\"><model name=\"manual_gate\"><static>true</static><pose>-3.5 .925 .31 0 0 0</pose><link name=\"body\"><collision name=\"box\"><geometry><box><size>1.05 .45 .62</size></box></geometry></collision><visual name=\"box\"><geometry><box><size>1.05 .45 .62</size></box></geometry></visual></link></model></sdf>"'
gz service -s /world/residential/remove --reqtype gz.msgs.Entity \
  --reptype gz.msgs.Boolean --timeout 3000 --req 'name: "manual_gate", type: MODEL'
```

Test B, seed 31 is the classroom scenario. It shows same-viewpoint replanning without relying on RGB-D target confirmation. Let the first dispatch, stop and detour complete. Test C shows viewpoint rejection and a different destination. The test runner creates a fresh output directory and isolates ROS domain and Gazebo transport. The full traces are under distinct run directories here. Earlier development traces and failed screenshot attempts remain available.

## Measured release results

| Controlled scenario, seeds 31–33 | Original viewpoint | Recovery and subsequent search | Paths | Observed fixture contacts |
| --- | --- | --- | --- | --- |
| A, clear | 314 reached in 3/3 | Next view 319 reached in 3/3 | Original 5.04 m | 0 |
| B, alternative entrance | 314 reached in 3/3 with the same goal ID | Local replan through kitchen in 3/3. Next view 312 reached in 3/3 | Original 5.04 m; updated 14.81–14.86 m | 0 |
| C, occupied goal | 314 rejected in 3/3 | New view 323 reached in 3/3 without redispatching 314 | Original 5.04 m; replacement planned from stopped pose | 0 |

All nine runs continued to their common three-view cap with no target confirmation. This was a path and viewpoint experiment with the target elsewhere in the apartment. Each run had active Gazebo contact streams and no nonfloor physical contact pair. The minimum chassis-circle clearance proxy was 6.3 cm in the B cohort and 12.7 cm in the C cohort, computed from native rover positions and fixture bounds. It is not a minimum clearance to all apartment geometry. C overlaps only a 5 mm rug layer in the canonical box audit, with no wall or furniture-box overlap.

**B, seed 31.** Path dispatched at 1.88 s approximately. The first qualifying obstacle return was recorded at 2.176 s. The raw-scan controller requested a stop at 20.162 s, and the settled-stop event came at 20.808 s after 4.2 cm of additional translation. A* took 271 ms wall time and issued a 14.86 m same-goal route. Across B the computation was 271–362 ms. Event stamps use the latest rover odometry timestamp. Planning latency uses a separate wall-clock duration.

**C, seed 31.** The evaluator inserted the box after dispatch. LiDAR detected it at 27.642 s, commanded a stop at 32.436 s and measured settling at 32.980 s after 3.0 cm of further translation. The bounded replan rejected viewpoint 314 at 35.700 s and the coordinator dispatched 323. The three C cases each excluded 31 candidate headings during reselection, and the final unsuccessful planning call took 11–16 ms.

**Removal.** In one control the box was removed just after the settled event and the already computed detour completed. In the braking-removal control, removal at 20.17 s gave the stationary planner time to observe free rays. It cleared the remembered occupancy and issued a 2.27 m remaining route through the original doorway. It reached viewpoint 314 with the same goal ID and reached the subsequent observation. Removal trace (private archive: `release-cleared-live-31/navigation.jsonl`)

### Matched scoring controls, seed 31

| Scenario and scoring | Selected view at the compared decision | Expected detection | Grid cost, m | Utility | Excluded by scoring |
| --- | ---: | ---: | ---: | ---: | ---: |
| B after same-goal recovery, static | 319 | 0.00724443 | 0.08343 | 0.00679472 | 0 |
| B after same-goal recovery, live | 312 | 0.00696580 | 0.08422 | 0.00664109 | 8 |
| C after failed goal, static | 323 | 0.01006415 | 0.79013 | 0.00939562 | 0 |
| C after failed goal, live | 323 | 0.00971916 | 0.86458 | 0.00899133 | 31 |
| Supplemental hallway fixture, first choice, static | 314 | 0.01024061 | 5.32964 | 0.00572557 | 0 |
| Supplemental hallway fixture, first choice, live | 240 | 0.00696275 | 2.79111 | 0.00472985 | 8 |

A static and live chose the same viewpoints with small localization differences. B retained the original destination during the detour in both arms. The later scores and selected headings differed. Both C arms rejected the blocked goal and reached the replacement. Live scoring changed the score and feasibility mask in C, with the same selected replacement. The supplemental pair shows a change in the first destination while both arms retain the same safety and replanning machinery. These are controlled demonstrations, not estimates of search success rates.

The early prototype B run generated an alternate route but then stopped during the tight forward turn. The short reverse egress was introduced for that case. One additional GUI B run also failed the original goal after planning a detour. The second GUI run reached viewpoint 314 and finished its allotted search. X11 capture failed in that run, while an earlier matched GUI run saved the path overlay. The SVG figures below are based on logged paths, actual tracks and measured returns, and remain available for presentation independently of WSLg. Reliable operation beyond the tested obstruction geometries is not established.

[Path figure](path-comparison.svg) · [Viewpoint figure](viewpoint-comparison.svg) · Earlier RViz capture (private archive: `release-B-static-31/rviz-path_replanned.jpg`) · [Full CSV](comparison.csv) · JSONL (private archive: `comparison.jsonl`)

Source updates are confined to the shared navigator, search coordinator, `navigation.py`, `viewpoint_search.py`, `search_visualization.py`, B14 RViz and launch parameters, plus evaluator and test tools. Legacy stop-and-fail behavior can be reproduced with `adaptive_replan:=false` while retaining the original scan stop. Previous randomized, benchmark and opportunistic artifacts were preserved. Backup parity (private archive: `preservation.txt`) · Build (private archive: `build-final.log`) · Regression tests (private archive: `regression-release.log`)
