# Opportunistic target detection during navigation

## Root cause

The original code accepted target messages during motion. It did not adjudicate them until a settled observation window.

- [TargetObserver.observe and check_pending](../../src/perception_sim/scripts/target_observer) synchronize RGB, depth and CameraInfo, detect the marker, obtain depth, transform the point into odom at capture time, and publish the capture-stamped `/target/position` and `/target/status`. Neither publish path depends on navigation state. The annotated image reports the observer's frame result.
- In the archived [residential_active_search](../../src/perception_sim/scripts/residential_active_search), `receive_status` and `receive_detection` only buffered notifications. The original `tick` moved from `navigation` to `observing` only after the navigation goal succeeded and `ready()` was true. `begin_observation` set a future capture window, and `record_observation` discarded captures outside it. During motion there was no target event path to cancellation or confirmation. The archived baseline is in `backups/pre-opportunistic-20261203-191742.tar.gz`.
- [Navigator.receive_goal, tick and finish](../../src/perception_sim/scripts/residential_navigator) own motion, follow the path and stop for navigation reasons. The navigator does not subscribe to RGB-D target messages. RViz showed frame-level detections even as the unchanged controller continued the route.

## Implementation

All three search policies use the same coordinator state transitions. The launch parameter is `opportunistic_detection` and defaults to true. When the owned goal is acknowledged as navigating, `ActiveSearch.interrupt_for_target` uses fresh status and position pairs with identical capture stamps and map TF at capture time. `moving_detection` requires two distinct positive frames with confidence at least 0.35, no older than 0.5 simulation seconds, separated by at least 75 ms and agreeing within 0.12 m in map coordinates.

The coordinator publishes the active navigator goal ID on `/navigation/cancel_goal`. `Navigator.cancel_goal` stops only if that exact ID is still active, so duplicate deliveries cannot cancel a later goal. The original Trigger interface remains available. The coordinator waits for terminal status and the navigator's settled readiness for that same ID, with a wall-clock bound. Only a fresh post-settle window can confirm. It first tries the original multi-frame confirmation rule with timestamp-consistent 3D points within 0.25 m of the moving estimate. In a development Test 3 run, eight fresh settled detections all had confidence 0.325, below the normal 0.35 cutoff. The opportunity-only fallback accepts confidence as low as 0.30 only with at least four distinct localized hits, at least 0.35 s of capture span, and at most 0.08 m pairwise separation. This leaves the deliberate-view confirmation and negative criteria unchanged. The JSONL verification records which rule confirmed. A successful confirmation updates and terminates as before. Failed verification logs recovery and returns to ordinary viewpoint selection once navigation is ready. The canceled candidate is already marked visited for selection. A five-simulation-second cooldown, suppression within 0.35 m of a failed target estimate while the rover remains within 0.75 m of that verification pose, and at most eight failed checks bound repeated interruptions. Deliberate observations can still confirm those locations.

The deliberate negative window, Bayesian negative likelihood and policy ranking remain unchanged. Moving negatives and failed opportunity verification never reduce belief. An interruption, settled verification outcome, confirmation capture and recovery are separate JSONL events. Distance since the first capture of the triggering pair is estimated from stamped localized poses through settling. Independent replay measurements can also use the Gazebo rover track. The observer and target marker formats are unchanged.

## Reproduction

```bash
cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select perception_sim active_lidar_search
source install/setup.bash
export PYTHONNOUSERSITE=1 OPENBLAS_NUM_THREADS=1 ROS_LOG_DIR=/tmp/opportunistic-ros
export LIBGL_ALWAYS_SOFTWARE=1 GALLIUM_DRIVER=llvmpipe
python3 src/perception_sim/test/run_opportunistic_trial.py /tmp/test3-baseline --mode baseline --domain 131
python3 src/perception_sim/test/run_opportunistic_trial.py /tmp/test3-enabled --mode enabled --domain 132
```

The runner uses the supplied scenario, placement and policy parameters, and explicitly sets both the simulation and wall search caps to 720 seconds. It makes no claims about a manual simulator physics seed or scheduling. The archived baseline recording here started before editing production files. The runner above can reproduce the old workflow in the current implementation with the feature disabled. Runtime logs for each arm are separate.

The single-frame and goal ownership control can be rerun from the same sourced workspace:

```bash
python3 src/perception_sim/test/check_opportunistic.py /tmp/opportunity-control --launch --domain 134
```

The controlled synthetic frames are external evaluator inputs against an absent scene. The initial single stamp must leave the first goal active. The controlled burst is withdrawn on interruption so it cannot be used for settled confirmation. The evaluator later publishes the canceled goal ID again and checks that the replacement goal succeeds.

The earlier Test 3 development arms are retained separately. The original stop-and-observe run continued from its first observed translating positive at 253.10 s to the terminal confirmation at 338.432 s on the simulation clock, traveling another 6.36 m in the native Gazebo XY trace. Its terminal elapsed search time was 337.10 s at Decision 24, compared with the user-reported manual 311.47 s at Decision 23. The first enabled development arm interrupted at 302.872 s, 0.472 s and about 0.08 m after the first capture in its qualifying pair. Eight settled frames at confidence 0.325 failed the original confidence threshold, and the search replanned and eventually confirmed at a regular viewpoint. This is the development observation that motivated the sustained-consensus fallback. Legacy trace (private archive: `baseline/decisions.jsonl`) · First enabled development trace (private archive: `enabled/decisions.jsonl`)

The next development arm allowed a new attempt after a change in viewing position. The first settled check was unconfirmed, and the second interruption confirmed at simulation clock 257.944 s. That demonstrates recovery and re-verification from a different approach, independently of the later weaker-confidence fallback. Retry development trace (private archive: `enabled-final/decisions.jsonl`)

The release false-positive and cancellation control passed. One fresh localized false frame did not interrupt. A separate consistent burst caused exactly one interruption. With no injected frames in the settled window, verification failed and replanned. A delayed repeat of the canceled goal's ID did not stop the replacement, which reached its goal. A separate unmodified absent scene exhausted two viewpoints with no confirmation or interruption; Environment A's settled floor target confirmed on its initial view with no interruption. Release control (private archive: `race-release/control.json`) · Absent (private archive: `absent/decisions.jsonl`) · Settled (private archive: `settled/decisions.jsonl`)

Two targeted regression cases cover stance-independent timestamps, confidence, matching position, distinct captures, spatial suppression and the weaker-confidence consensus rule. Both ROS packages built and 45 tests passed. Earlier experimental files remain byte-identical to the backup. Build (private archive: `build-release.log`) · Tests (private archive: `regression-release.log`) · Preservation check (private archive: `preservation.txt`)

## Release comparison

| Test 3 arm | First recorded translating positive, simulation clock | Confirmed capture, simulation clock | Elapsed search | Decision | Travel after first translating positive |
| --- | ---: | ---: | ---: | ---: | ---: |
| Archived stop-and-observe | 253.10 s | 337.70 s | 337.10 s | 24 | 6.36 m |
| Opportunistic release | 303.40 s | 329.80 s | 328.89 s | 23 | 2.19 m |

The baseline recorder joined at 108.342 simulation seconds. Translating positives are detected captures with nearby native Gazebo track speed greater than 0.04 m/s, so this physical-track metric excludes in-place turns. A qualifying trigger additionally requires both confidence and localized position consistency. The release interrupted the first qualifying pair after 0.216 s and 0.021 m of estimated coordinator travel. That verification was unconfirmed and replanned. The second interruption was requested at 328.336 s, 0.436 s after the first frame of that pair. The rover was settled at 329.386 s. The confirmed capture was 329.80 s, and the coordinator terminated at 330.512 s. Aggregate localized travel from the successful pair's first frame through verification was 0.082 m. The successful release used the standard verification rule. The sustained fallback passed regression tests, with no claim that it confirmed this run.

The release finished 8.21 simulation seconds sooner in this specific comparison. The time of first detection and the rover route differed between the two independent simulator runs. These observations establish that the rover can interrupt, verify and end search before reaching a waypoint, with no population estimate of search speedup. The intermediate attempts and test harness failures remain in distinct directories. The 2,536 prior experiment and documentation files matched the backup, and the Phase 5.8 formal manifest retains its original source hashes. Machine-readable comparison (private archive: `comparison.json`) · Release decisions (private archive: `enabled-release/decisions.jsonl`) · Release source hashes (private archive: `release-source.sha256`)
