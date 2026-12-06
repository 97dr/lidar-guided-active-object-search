# Phase 5.8 development validation

## Preservation

The complete source, Phase 5.6–5.7 manifests, results and frozen configuration are archived in `backups/pre-phase58-20261203-051536.tar.gz`. All original experimental paths remain available. The Phase 5.6–5.7 12-run sample remains exploratory. No remaining run from that manifest was launched, and its target placements and outcomes were not used for tuning.

## Search diagnosis

The development coverage reduction (private archive: `previous-coverage.json`) reconstructs the canonical likelihood from logged settled goals, pinhole calibration and the Phase 5.6 detector assumptions. It counts a hypothesis only if its modeled detection likelihood is positive. Because those older traces omit camera pose at the exact timestamp and the per-hypothesis live mask, these are static-model coverage estimates. New traces include the measured map-frame base pose at capture when TF is available. Room probabilities in the reduction are an approximate replay of the actual Bayesian update from those poses. The robot receives no room labels.

| Development setup | Valid negatives | Distinct lattice stations, excluding spawn | Unique hypotheses | Repeated hypothesis exposures | Observation rooms |
| --- | ---: | ---: | ---: | ---: | --- |
| Level 0, nearest | 12 | 2 | 110 | 117 | Hallway |
| Level 2, nearest | 12 | 2 | 110 | 117 | Hallway |
| Level 2, NBV | 5 | 2 | 241 | 17 | Hallway and living |
| Level 2, revised fixed sweep | 9 | 8 | 210 | 179 | Hallway |

The fixed sweep moved to distinct stations yet still repeated much of the modeled hallway coverage. Nearest spent its entire viewpoint budget in the hallway. The level-2 NBV miss had low overlap in this sample and sampled different hypotheses at the same station by changing heading. After its modeled negatives, probability was 0.1533 in living and 0.1883 in dining, where no observation was taken. Five negative windows tested only about 12% of the 2,014 hypotheses. The prior renormalizes unseen hypotheses upward relative to visible misses. It cannot supply evidence for an unvisited room. The development evidence supports testing longer budgets and fixing feasibility before altering heading novelty, candidate density, or room order.

A recheck of original independent detector-development data found a two-frame confirmation feasible at 12 of 13 stations inside 2.4 m and one of six beyond it. The assumed model averaged 0.408 inside and assigned zero outside. The outside success was at 2.91 m. Stations share four setups, and the dev probes are selected clear viewpoints, so these counts do not justify fitting a new calibration across randomized occlusions. The existing probability model and the 0.0008 travel penalty are retained. The prior Phase 5.6 development score sweep showed that 0.012 sent the robot to nearby hallway poses, while 0.0008 allowed a first living-room route. Calibration recheck (private archive: `calibration-recheck.json`)

## Blocked-doorway diagnosis and correction

The instrumented baseline reproduced the first emergency stop, 551 excluded headings and `no_reachable_view` at 21.33 simulation seconds. The nearest live return was 0.364 m on retry. The former inflated radius was 0.49 m. One inside-margin start cell caused the entire Dijkstra cost field to return infinity before graph search, despite fresh hits and sufficient measured space to move away. Comparison with the native truth track put the rover at least about 0.36 m from the fixture footprint. The archived baseline recording and the current instrumented replay both point to the same start-cell failure. Gazebo contact messages identified supporting wheel and caster contacts with the floor, with no rover–fixture pair in the instrumented baseline. Baseline decisions (private archive: `recovery-baseline/b14-delayed/decisions.jsonl`) · Baseline contact pairs (private archive: `recovery-baseline/b14-delayed/contacts.json`)

`navigation.LiveRoutes` uses the original inflated search graph outside the start region. A bounded connector can enter that graph from within the margin only when static clearance holds, measured distance stays above the body clearance guard, and separation from every nearby return grows along the connector. Each connector is at most 0.40 m. The graph search still excludes the inflated obstacle. The navigator and coordinator build the same overlay from timestamped legitimate scan residuals and retain their separate emergency stop. The coordinator rescores destinations after the navigator aborts and stops; the navigator computes a locally feasible A* route for the next goal. It does not replace emergency stopping with uninterrupted motion. This applies equally to fixed, nearest and NBV when `live_navigation:=true`. Prior launches default to the preserved navigation behavior. No changes were made to the Bayesian equation, detection model, or NBV objective.

The deterministic doorway test gives 0 reachable headings with the legacy path-cost query and 528 with the bounded start connector and the representative measured-space geometry. A separate test rejects an unsafe close start and restores the original route with no live obstacles. Short-lived evidence remains short-lived, and obstacles can disappear from the overlay when no longer visible. The controller always monitors the raw scan; obstacle persistence and vehicle escape from genuine contact remain outside the tested correction.

## Recovery acceptance

| Development trial | Observed terminal result | Successful goals after first stop | Room trace |
| --- | --- | ---: | --- |
| Legacy, persistent doorway | No reachable view after the fresh-scan retry, 21.33 s | 0 | Hallway |
| Shared live routes, persistent doorway | Simulation deadline, 100.21 s | 4 | Hallway |
| Shared live routes, obstruction removed after stop | Simulation deadline, 100.16 s | Continued observations in living | Hallway → living |
| Closer obstacle, no safe start connector | No reachable view after bounded retry, 2.30 s | 0 | Hallway |

The persistent fixture left 527 headings reachable on the first development replanning decision. NBV resumed with view 196 and achieved four observation goals. It later attempted another view in the living room and hit the emergency stopping envelope again, showing the remaining limits of short-lived and partial obstacle evidence. The deadline cancelled the last goal. The temporary fixture was removed after the first failed goal, permitting a new living-room choice. The near-stop case displaced the rover by less than a micrometer in the sampled XY trace. No absent-target recovery trial confirmed a remote. The Gazebo contact streams were active during all instrumented tests and reported floor or rug support pairs only. The unsuccessful early evaluator runs are retained, including the Gazebo fixture service acknowledgement failures that were resolved by observing the fixture in native simulation poses. The coordinator and navigator never use that instrumentation.

[Persistent and temporary results](recovery-validation/results.jsonl) · Near-stop decisions and contacts (private archive: `trap-validation/b14-trap/`) · [Randomized isolation](isolation/summary.json). The three live-navigation isolation runs produced identical static prior, candidate and likelihood cache hashes and selected view 314 with the same top ten. The observed coordinator graph had no simulator world-pose or evaluator contact topic input.

## Reproduce development

```bash
cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select perception_sim active_lidar_search
source install/setup.bash
export PYTHONNOUSERSITE=1 OPENBLAS_NUM_THREADS=1 ROS_LOG_DIR=/tmp/phase58-ros
export LIBGL_ALWAYS_SOFTWARE=1 GALLIUM_DRIVER=llvmpipe QT_QPA_PLATFORM=xcb
python3 src/perception_sim/test/run_phase58.py /tmp/phase58-budget-repeat --mode budgets
python3 src/perception_sim/test/phase58_budgets.py /tmp/phase58-budget-repeat
python3 src/perception_sim/test/run_phase58.py /tmp/phase58-recovery-repeat --mode recovery
python3 src/perception_sim/test/audit_leakage.py /tmp/phase58-isolation-repeat --randomized --live-navigation
```

Use separate DDS domains and partitions for concurrent launch sessions. For an interactive run in a fresh shell, source the same setup and launch:

```bash
ros2 launch perception_sim multiroom_search.launch.py \
  target:=random target_seed:=58041 target_room:=bedroom clutter_level:=1 clutter_seed:=58011 \
  travel_weight:=.0008 max_views:=48 max_seconds:=470.0 sim_seconds:=360.0 \
  live_navigation:=true recover_live:=true
```

The production edits are `navigation.py`, `viewpoint_search.py`, `residential_active_search`, `residential_navigator` and the shared residential search/navigation launchers under `src/perception_sim`. The test tools include `run_phase58.py`, `check_phase58_detour.py`, `phase58_coverage.py`, `phase58_budgets.py`, `phase58_protocol.py`, `test_live_routes.py` and contact/audit additions to existing evaluators. Build (private archive: `build.log`) · 43 regression tests (private archive: `regression-final.log`) · Preservation checksum verification (private archive: `preservation.txt`)

A separate navigation test held the west doorway blocked and requested the same living-room pose twice. The first 5.04 m plan used the static doorway and stopped on live LiDAR. After settling, the navigator used eight measured residuals and published a 15.05 m route east along the hallway, through the kitchen and through the north cross-room opening into the living room. It reached the requested pose and heading. This verifies autonomous *route generation and following* for a known destination while the obstruction persists. The evaluator issued the second goal to isolate local replanning from the search policy's high-level goal selection. The three recovery experiments separately verify high-level automatic behavior. Published routes, statuses and native simulator track (private archive: `navigation-detour.json`)

Time-aligned localization checks were also consistent with the inflation diagnosis. The contact-instrumented baseline sampled a maximum XY error of 8.0 mm over 20 aligned pairs. The completed persistent recovery run sampled 1,008 aligned pairs, with median error 4.2 mm and maximum 17.3 mm. These errors are substantially smaller than the gap between the old stop position and planning margin. Baseline localization (private archive: `recovery-baseline/b14-delayed/localization.json`) · Recovery localization (private archive: `recovery-validation/b14-delayed/localization.json`)

The offline lattice sweep found 1,873 hypotheses with at least one nonzero likelihood at 0.65 m spacing, 1,817 at 0.85 m and 1,767 at 1.05 m. The finer grid increased cached headings from 552 to 1,224 and cache size from 4.45 to 9.87 MB for 56 additional covered hypotheses in the canonical model. The coarser grid lost another 50 hypotheses. This supported retaining 0.85 m. The station and detector assumptions are shared across all policies. Sampling sensitivity (private archive: `lattice-sensitivity.json`)

The formal launch candidate uses a common 125 s per-goal timeout. The coordinator allows five additional seconds for acknowledgement; each policy retains the same overall simulation deadline. The explicit navigation-only detour was run with that 125 s allowance. The earlier four budget-development runs used the original shorter per-goal default, so they do not measure the effect of the timeout extension. An isolated absent-target smoke test loaded the finalized timeout settings and terminated at the one-observation cap. Final timeout smoke trace (private archive: `final-config-smoke.jsonl`)

To inspect the source used for Phase 5.6–5.7, extract the archive into an empty alternate directory. Its experimental outputs and freeze hashes remain in the original workspace.

## Budget study and formal recommendation

Four B14 development trials used independently seeded targets in each room and three randomized clutter objects per apartment. Each ran until confirmation or 360 simulation seconds with a 48-view cap. The 130 and 240 s results are nested prefix measurements from those runs. They exclude observations whose capture fell after the checkpoint, and use the simulator track up to that time. They are a coverage comparison without separate reset variance estimates.

| Simulated time cap | Confirmed | Median distinct rooms entered, excluding hall | Median hypotheses covered by valid negatives |
| --- | ---: | ---: | ---: |
| 130 s | 1/4 | 1 | 340 |
| 240 s | 1/4 | 1.5 | 564 |
| 360 s | 2/4 | 3 | 834 |

Living was confirmed at 76.14 s. Dining was confirmed on attempt 24 at 351.12 s. Bedroom entered all four rooms without confirmation, and the kitchen-target run entered three rooms without ever entering the kitchen. The evaluator-only marker-center ray audit found no unobstructed in-frame sampled view in either failed run. It found a clear sampled ray at each of the two confirming poses. A separate canonical lattice scan with the generated clutter overlaid found 16 potential geometric views of the bedroom marker and 27 of the kitchen marker. The missed trials are consistent with inadequate coverage of their useful poses even after the deadline extension. This does not establish failure of the detector or prove that all physically possible camera positions are reachable.

[Checkpoint table](budgets/checkpoints.csv) · Room-level remaining mass and coverage (private archive: `budgets/checkpoint-coverage.json`) · Actual-pose target ray checks (private archive: `budgets/target-ray-audit.json`) · Static target feasibility (private archive: `budgets/static-target-feasibility.json`) · [Raw runtime results](budgets/results.jsonl)

Recommend 360 simulation seconds and at most 48 attempts per trial for all three policies, with the shared live-navigation overlay, fixed coverage baseline and 0.0008 NBV weight unchanged. The longer budget permitted a confirmation and substantially more spatial coverage in the development set. This small scale study is not a claim of improved formal success. The four trials averaged 4.90 wall minutes, implying roughly 4.9 hours for 60 similarly distributed sequential primary trials. If most runs consume the deadline, allow about 6.2 hours at the observed headless speed plus the separate absence controls. The new independent manifest specifies 20 scenarios, 60 paired policy runs, rotated order, two absent controls and hashes of the production files. No formal runs were started. [Frozen independent manifest](formal-manifest.json)

The final builds succeeded and 43 tests passed. Release build (private archive: `build-release.log`) · Release tests (private archive: `regression-release.log`)
