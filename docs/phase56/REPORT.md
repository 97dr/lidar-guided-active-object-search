# Phase 5.6–5.7 randomized Environment B14

## Readiness and reproducibility

The source and previous results were archived before implementation in `backups/pre-phase56-20261203-030554.tar.gz`. All earlier environment worlds, maps, experiment files and the Phase 5.5 isolation audit remain available.

In `residential_active_search`, `ActiveSearch.tick` builds the camera likelihood cache in the waiting state. The next observation requires pose, stopped-navigation status and usable RGB-D observer input received after cache construction, with independent age checks for each. Once cache and sensors are ready, the first window begins and the simulation budget starts. The startup deadline is 20 wall seconds. A window can retry twice on the same stationary goal, with a four-second readiness deadline per retry and a four-second in-window acquisition limit. Retries retain the original decision ID and do not use another view. If the initial event fails after retries or while waiting for readiness again, search terminates without recording a spent view. Later invalid observations and navigation failures are logged separately and cannot reduce belief. The navigator still owns velocity commands.

The headless positive-path startup test took 691 ms to build the cache and collected eight negative frames at the initial pose. A one-view trial exhausted its budget with one valid observation. With RGB-D observation disabled, the operational node reported `startup_timeout` with zero attempts, elapsed search simulation time zero and exactly unchanged entropy. Normal startup (private archive: `startup.jsonl`) · Missing observer (private archive: `startup-missing.jsonl`)

## Randomized scene and isolation

The scenario module `randomized_apartment.py` uses separate seeded NumPy generators for clutter and target position/heading proposals. Each extra obstacle rests on the ground in a compact envelope sized like a household carton, suitcase, container, basket or stool. Visual and collision proxies use the same box with different sizes and colors by type. They are lightweight and have no open basket or stool geometry. Random placement rejects overlap and keeps 34 cm of axis-aligned separation from other solid geometry where their heights overlap. It reserves the central corridor and vicinity of doorways. There is also a simulated carton across the northwest doorway and a separate evaluator-controlled late insertion. This is a scene geometry check. It does not establish passability for every placement or ensure that no furniture can be occluded.

Target positions begin from existing support hypotheses, receive independent jitter up to 6.5 cm in each horizontal axis and a uniform heading, and then undergo oriented footprint support and conservative bounding-box intersection checks. Rejection against the clutter can change the accepted placement while leaving the underlying target RNG stream independent. The sampler supports elevated, floor, near-furniture and under-furniture strata as well as absent targets. Trial difficulty uses actual randomized geometry in a separate evaluator-only pinhole and box ray test on the marker center. The count is over positions locally clear of clutter on the static candidate lattice, without a clutter-aware global connectivity check. Zero predicted views means unobservable on that discretization under those assumptions. Marker facing, image resolution, material and detector reliability can limit real observations even at positive counts.

`residential_navigation.launch.py:configure` forwards the generated SDF only to Gazebo. `Scene.load` rejects the temporary target or unknown-clutter models, and the active-search launch still passes the canonical geometry, original LiDAR-height map and original collision map. Trial seeds, clutter poses, room metadata and evaluator visibility remain on the simulator or evaluator side. In the three fixed-seed runtime audit conditions (vary target while holding clutter fixed, then vary clutter), prior, cache, and candidate SHA-256 values matched. All chose 314 with the same top ten after a valid initial negative and zero live residual hits. The coordinator, navigator and observer graphs had no native Gazebo world/model inputs. [Raw isolation audit and weight sweep](randomized-isolation/summary.json)

## Decision policies and live constraints

A replay of the development initial observation showed that 0.0008 probability units per equivalent meter selected living-room pose 314 for a 5.315 m grid route with .01024 expected detection. At .0015 the first choice moved to a nearby hallway station, and at .006 and .012 it selected hallway heading 216 with .00292 expected detection and .377 m grid cost. The old .012 weight makes even a one-meter cost larger than most per-view expected detection scores at the B14 hypothesis count. The proposed freeze uses .0008 to permit multi-meter routes when the modeled detection gain merits them. No target room rule is involved. One local score sweep and the development pilot cannot identify an optimal weight.

The original fixed lawnmower remains selectable. The benchmark fixed sweep rotates its static serpentine lattice order to the closest initial station. At each station it ranks headings by static summed likelihood and visits each station once before taking another heading anywhere. It follows that order while skipping currently unreachable stations. It does not use trial truth, observations, or posterior belief to reorder the route. Nearest unvisited and NBV retain the same candidate coordinates and individual heading novelty logic. Benchmark comparisons include the original fixed-sweep failures as separate development evidence, not as interchangeable results for the revised policy.

Live LiDAR returns inconsistent with the reference slice must recur on adjacent scans. These short-lived measurements inflate the Dijkstra scoring graph, can suppress candidate camera rays crossing the scan-height patch, and veto a dispatched route when the static A* path crosses a hit. They do not rewrite the canonical maps or reconstruct 3D occlusion. The controller continues to monitor raw scan clearance even in static-scoring ablations. The static-scoring arm also retains live occlusion shielding in the negative update to isolate candidate scoring. Measured patches expire within 0.85 simulation seconds, so obstacle knowledge can be lost around a corner. An opaque obstacle extending above or below the scan plane may hide a target without blocking the modeled 3D ray. The Bayesian update is therefore approximate under new occlusion. `update_belief:=false` holds scoring mass constant while preserving window adjudication, coverage logs and confirmation.

## Commands

```bash
cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select perception_sim active_lidar_search
source install/setup.bash
export LIBGL_ALWAYS_SOFTWARE=1 GALLIUM_DRIVER=llvmpipe QT_QPA_PLATFORM=xcb
ros2 launch perception_sim multiroom_search.launch.py \
  target:=random target_seed:=943 target_room:=living \
  clutter_seed:=847 clutter_level:=1 travel_weight:=.0008 recover_live:=true
```

Use `blocked_door:=true` to add the northwest doorway obstruction or `target:=none` for absence. Omit the optional scenario arguments to use the preserved static apartment presets. In a new directory, the evaluator accepts `--suite development` or `--suite heldout`, and `--mode policies|lidar|belief|absent|dynamic`. `--manifest-only` materializes all seeded scenarios without starting Gazebo. `--replicates 1` restricts the primary benchmark to the first replicate at every level using predeclared scenario order. A run is successful only when the observer confirms the target. Efficiency among confirmed trials is reported separately from elapsed simulation time and truth-track travel for all completed trials. Initialization time is excluded from simulation search time but included in wall runtime. Navigation failure and deadline cancellation are separate metrics in the new runner.

## Development evidence and protocol freeze

The development pilot used two randomized placements, one on a living-room support at level 0 and one in dining at level 2. Every policy used 12 attempts and 90 simulation seconds. NBV confirmed the level-0 target in 39.97 simulation seconds after traveling 4.99 m and entering the living room. It searched the living room first again at level 2, with no confirmation by the deadline. Nearest stayed in the hallway on both seeds and spent all 12 attempts in roughly 64 s. The revised fixed sweep did not confirm either target by 90 s. It covered around 6.8 m in the hallway on each. The old fixed route spent up to eight headings at one station, and terminated without reachable viewpoints on the cluttered configuration. The result supports using a spread-out fixed sweep as the baseline and shows that lowering the NBV weight alone does not produce early room coverage on every scenario. [Development runs](development/results.csv) · [Replacement fixed controls](development-fixed-coverage/results.csv) · [Confirmed trajectory](development/trajectory.svg)

Individual development runs took approximately 45–96 wall seconds at a 90 simulation-second cap. At these durations the full 60-run study would require approximately 45–96 minutes of headless simulation, with potentially longer runs under the larger held-out cap. The frozen study uses 16 attempts and 130 simulation seconds for every policy and one predeclared replicate per level as a balanced subset. The manifest retains all 20 randomized configurations, target and clutter seeds, object coordinates, geometric visibility category and rotated policy order. The restriction was applied before starting any held-out runs. [Manifest](heldout/manifest.json) · [Frozen source hashes](heldout/frozen-source.sha256)

The fixed blocked-doorway development check kept identical safety in both arms. The first decision was common because the stationary scan did not generate confirmed live residuals at startup. Static scoring retried three destinations near the blocked route and each was stopped by the navigator. Live scoring had one failed route, then eight residual returns caused all 551 remaining headings to be excluded. It waited for fresh scans once and terminated with `no_reachable_view` when the blockage persisted. This saved repeated infeasible dispatches on this fixture. It did not show a successful detour. The conservative inflation can leave the robot’s already-stopped pose inside the live margin. Such cases can safely stop but require a separately validated retreat or planner integration to recover. [Blocked doorway logs and comparison](doorway-check/results.csv)

The following files implement this phase under `src/perception_sim`:

- `scripts/residential_active_search` implements the readiness barrier, observation retry, fixed sweep selection and fixed-prior ablation toggle.
- `perception_sim/randomized_apartment.py` generates clutter, target proposals and evaluator visibility. `viewpoint_search.py` contains the search policy helpers and `search_geometry.py` excludes trial models from operational priors.
- `launch/multiroom_search.launch.py`, `launch/residential_active_search.launch.py` and `launch/residential_navigation.launch.py` route simulator-only trial options and preserve static defaults.
- `test/run_phase56.py`, `test/report_phase56.py`, `test/test_randomized_apartment.py` and extended `test/audit_leakage.py`, `test/run_phase4c.py`, `test/phase5_gate.py` supply evaluation and non-operational test tools.

The following command reproduces the registered subset. Use a new output path when collecting a fresh copy. Allow local transport in the execution environment and use a writable ROS log directory.

```bash
export PYTHONNOUSERSITE=1 OPENBLAS_NUM_THREADS=1 ROS_LOG_DIR=/tmp/b14-ros
python3 src/perception_sim/test/run_phase56.py /tmp/b14-heldout \
  --suite heldout --replicates 1 --weight .0008 --budget 16 --seconds 130
MPLCONFIGDIR=/tmp/b14-mpl python3 src/perception_sim/test/report_phase56.py /tmp/b14-heldout
```

## Runtime controls and live demonstration

All three absent controls reached the common three-attempt budget without confirming a target. The easy fixed-prior versus posterior pair both chose 314 and confirmed on attempt two in 40.13 and 39.72 simulation seconds, respectively. The fixed-prior arm retained entropy 6.889405 nats throughout; the posterior arm ended at 6.457141 nats. This pair verifies the ablation switch and supplies no evidence of efficiency gain from belief updates on the easy case. [Absent controls](absent-check/results.csv) · [Belief pair](belief-check/results.csv)

In the dynamic doorway test the evaluator placed the obstruction after the first goal dispatch. Both arms chose 314 initially and the controller stopped before the blockage. Static scoring dispatched three failed goals. Live scoring dispatched one, then excluded 551 remaining headings and stopped after a fresh-scan retry. This reproduced the blocked-start failure mode in the GUI without forcing a detour. [Dynamic doorway pair](dynamic-check/results.csv)

For a more informative live demonstration, a second controlled fixture inserted a carton in the hallway during the initial observation. Static scoring selected living-room viewpoint 314, and the navigator stopped its westbound motion. With live scoring, four transient scan hits made eight headings unreachable and changed the top-ranked destination from 314 to 240, east in the hallway. The rover reached 240, then 250 and 290, and stopped on budget after 35.09 simulation seconds without confirming the living-room target. This demonstrates a change of destination and genuine motion under a new obstacle. It is a development example, and changing course did not lead to target acquisition. [Pair and decision traces](hallway-demo/results.csv) · Gazebo (private archive: `hallway-demo/l0-0-live/gazebo.jpg`) · RViz (private archive: `hallway-demo/l0-0-live/rviz.jpg`)

From a sourced workspace with WSLg, launch the paired demonstration using a fresh output directory:

```bash
export LIBGL_ALWAYS_SOFTWARE=1 GALLIUM_DRIVER=llvmpipe QT_QPA_PLATFORM=xcb
export PYTHONNOUSERSITE=1 OPENBLAS_NUM_THREADS=1 ROS_LOG_DIR=/tmp/b14-ros
python3 src/perception_sim/test/run_phase56.py /tmp/b14-hallway-demo \
  --suite development --mode near --gui --weight .0008 --budget 4 --seconds 55
```

The build passed for both packages, and 41 regression tests passed. Standalone SDFormat strict validation returned exit 255 and emitted the same diagnostics for a generated level-3 trial and the unmodified B14 world, including existing duplicate names in the bed link. Those base-world diagnostics remain. Gazebo loaded the randomized worlds during runtime verification. Build (private archive: `build.log`) · Tests (private archive: `regression-coverage.log`) · SDFormat diagnostics (private archive: `sdf-check.log`)

The separate cluttered Bayesian pair had the same first viewpoint. Holding the prior fixed yielded views 314 → 323 → 305 → 392 and 7.65 m of travel. Updating the posterior yielded 314 → 319 → 313 → 324 and 5.93 m of travel. Both reached the 75 simulation-second deadline without confirmation. Final entropy was 6.889405 nats with a fixed prior and 6.849534 nats with updates. Shorter travel on a failed run is not evidence of better successful-search efficiency. [Cluttered Bayesian pair](belief-clutter-check/results.csv)

As an evaluator-only cross-check, overlaying the manifest boxes on a private copy of the collision raster and flood-filling it at the robot's planning radius left at least 50 of 69 lattice stations reachable in every generated layout, with at least three stations available in each room. The largest nearest-hypothesis center distance among all 20 targets was 7.27 cm. This evaluates spatial access and position quantization in the raster. It does not imply that the live controller follows those offline routes, or that all targets are visible. The overlay and target distances were computed after manifest generation and were never passed to the robot. [Private raster coverage](heldout/geometric-coverage.json)

A byte-for-byte archive comparison verified all 147 prior B14 and ground-truth-audit evidence files. Preservation check (private archive: `previous-results-parity.txt`)

## Frozen held-out results

All 12 registered runs completed in 20.94 summed wall minutes. This was one predeclared randomized configuration per clutter level, with three policy resets for each configuration. The remaining 48 primary runs in the manifest were not executed. All 12 startup observations were valid negatives. No adjudicated observation was invalid and no navigation goal failed in the held-out subset. Deadline cancellations are recorded separately. The simulation median RTF was 0.999×, the median of per-trial decision medians was 17.2 ms, and peak sampled coordinator RSS was 220,036 KiB. The median of per-trial median localization errors was 5.8 mm against time-aligned simulator XY truth. [Protocol verification](heldout/protocol-verification.json)

| Policy | Confirmed | Median sim time, all runs | Median travel, all runs | Confirmed-only time and travel |
| --- | ---: | ---: | ---: | --- |
| Fixed coverage | 1/4 | 130.18 s | 12.59 m | 41.99 s, 3.65 m |
| Nearest unvisited | 0/4 | 80.18 s | 1.07 m | No confirmed runs |
| Bayesian NBV | 1/4 | 130.05 s | 7.43 m | 39.91 s, 4.99 m |

NBV alone confirmed the level-0 living-room target. Fixed coverage alone confirmed the level-2 kitchen target from a hallway viewpoint. All policies missed the level-1 bedroom target and level-3 elevated dining target. The dining target was physically supported and had zero geometric marker-center views in the registered lattice model. This label does not establish invisibility from unsampled camera poses. Nearest remained in the hallway in all four runs and exhausted its viewpoint budget sooner. Its shorter runs mostly reflect local exploration followed by failures. Fixed and NBV each won one discordant scenario against the other, and neither succeeded on the other two. The 95% Wilson intervals are 4.6–69.9% for each 1/4 result and 0–49.0% for 0/4. Each clutter level used a different target, so these results cannot separate clutter effects from target room, orientation and difficulty.

Median per-trial decision latency was 16.6 ms for fixed, 11.9 ms for nearest and 128.0 ms for NBV in these routes. This includes path and live visibility computation under different poses and scan returns. It is an observed operational cost comparison, with no controlled isolation of each operation's runtime. The sparse travel graph and cached camera visibility remain practical for a discrete decision after the robot stops, though reevaluating candidate rays in the presence of live hits adds work.

[All 12 raw CSV results](heldout/results.csv) · [JSONL](heldout/results.jsonl) · [Success and timing figures](heldout/metrics.svg) · [Paired results by geometry](heldout/paired-outcomes.svg) · [Aggregate and successful-only statistics](heldout/summary.json) · [Hallway live-scoring figure](hallway-demo/live-decisions.svg)
