# Safety audit of the plan-history demonstration

The reproduction ran the original B14 GUI route, fixture poses, goal sequence, and removal-on-stop-request timing. Contact sensors and telemetry were added only to the evaluator. The native Gazebo contact reports distinguish fixture pairs from ordinary support contact. In the final instrumented repeats, the rover pose and actual carton presence come from the same Gazebo message and timestamp. Wheel odometry and observed Twist commands are logged separately. ROS Twist has no header, so command receive times use the evaluator's latest simulator clock. The contact-sensor activation counts are included in the raw trace.

## Code and geometry audit

- `Navigator.receive_scan` accepts capture-stamped `/scan`. The ordinary obstacle event is raised when confirmed returns are near the live route. The automatic stop is a later event, when `stopping_clear` rejects the swept stopping envelope. In the GUI case the rover can travel toward a detected object while clearance still exceeds that envelope.
- `Navigator.tick` publishes a zero Twist before recording `stop_requested`. A dedicated `replanning` branch calls `recover_path` and returns before the follower runs. Recovery keeps issuing zeros until `stopped()` verifies a settled rover and the planner accepts a route from the current pose. The next tick again enforces static tracking clearance and the live stopping envelope before publishing motion. The audited GUI graph had a single velocity publisher, `residential_navigator`. Persistent history drawing subscribes to no velocity topic and does not issue commands.
- The chassis envelope is 0.46 × 0.34 m. Its conservative circumscribed radius is about 0.286 m. The raw-scan guard adds 0.035 m in translation or 0.045 m during turning and checks the signed stopping segment. At the 0.22 m/s speed cap the modeled segment extends 0.182 m, using the configured 0.55 s reaction allowance and 0.40 m/s² braking model. The static planning radius is 0.39 m, with another 0.10 m for live obstacle inflation. Those planning and stop margins are separate. The reverse recovery connector remains subject to signed raw-scan checks.
- The original GUI cartons measure 0.32 × 0.48 × 0.60 m. The LiDAR plane is at 0.30 m above floor at nominal ride height. Both fixtures intersect the beam. The evaluator creates each ahead of the rover after the corresponding navigation goal is acknowledged. It requests removal immediately after the physical stop command, before the navigator's settled notification. Thus resumed motion can legitimately cross the former carton footprint. This audit cannot establish exactly what appeared on the user's display.
- The production controller, safety margins, NBV, perception, localization and path visualization were unchanged during this audit. The changes add instrumented reproduction and analysis. Early evaluator attempts with incomplete native pose telemetry are retained separately. An isolated screenshot failure is independent of the simulator physics trace.

Relevant source is `scripts/residential_navigator` (`tick`, `recover_path`, `stopped` and `drive`), `perception_sim/navigation.py` (`stopping_clear`, `LiveRoutes`), `worlds/multiroom14_residential.sdf` (chassis, LiDAR and DiffDrive), and `launch/residential_navigation.launch.py` (evaluation-only contact sensors).

## Measured results

| Case | Fixture contacts | Minimum chassis-circle clearance while fixture present | Stop request to low native speed / settled | A* wall time | Outcome |
| --- | ---: | ---: | ---: | ---: | --- |
| Exact GUI repeat 1, two obstacles | 0 | 20.3 cm | 0.40 s / 0.61–0.71 s | 0.52–1.01 ms | All three goals reached |
| Exact GUI repeat 2, two obstacles | 0 | 18.6 cm | 0.40 s / 0.65 s | 0.44–0.45 ms | All three goals reached |
| Exact GUI repeat 3, two obstacles | 0 | 20.2 cm | 0.40 s / 0.61 s | 0.43–0.66 ms | All three goals reached |
| Persistent single doorway carton | 0 | 6.6 cm | 0.40 s / 0.65 s | 221.73 ms | Same-goal detour reached 314, then 312 |
| Fully blocked endpoint | 0 | 13.2 cm | 0.30 s / 0.58 s | 9.71 ms, final infeasible attempt | Rejected 314, reached 323 |
| Extra single-carton hold until settled | 0 | 17.0 cm | 0.40 s / 0.61 s | 375.09 ms | Safe stop recorded and detour issued. Earlier evaluator timeout interrupted this run before a terminal result. |

Clearance is the distance from the native rover center to the axis-aligned carton footprint minus the chassis-circle radius. It conservatively bounds clearance to the fixture and is not clearance to all apartment geometry. Low speed means below 0.026 m/s over three consecutive 50 ms native-pose intervals. The later settled event uses the controller's velocity thresholds plus a dwell.

Across the exact cases, initial clearance on appearance was 0.904–0.924 m. The nearest confirmed residual at detection was 1.184–1.208 m from the center. The first carton was detected about 8.5 simulation seconds before the stop command, and the second about 3.4–3.5 seconds before. The rover translated another 4.4–4.8 cm after the stop request while braking. In GUI repeat 3 the separate continuous recorder observed zero Twist messages about 30–34 ms after the logged request, then 11 zero commands and zero nonzero commands in each brake hold. Wheel-odom linear speed began near 0.22 m/s and fell below 0.026 m/s after roughly 0.37 s. The first two exact runs recorded the zero transition but had sparse ROS motion samples during the fixture RPC. Native motion and contact telemetry continued.

The simulator pose stream showed that each carton disappeared before the rover crossed its old footprint. Native Gazebo reported no fixture contacts. The exact reproduction did not reproduce the reported contact. Because the persistent and fully blocked controls also stopped before contact, no navigation change was justified by the measured evidence. This does not validate other fixture placements, concurrent command publishers or conditions outside the tested simulator runs.

[Full timestamps, distances and outcomes](summary.json) · [GUI 3 raw pose and contacts](verified-gui-3/safety-trace.json) · [Continuous command and odometry trace](verified-gui-3/independent-motion.json) · Persistent single (private archive: `persistent-single/navigation.jsonl`) · Blocked (private archive: `blocked/navigation.jsonl`) · 50 passing tests (private archive: `regression.log`)

## Reproduce the exact GUI scenario with contact audit

```bash
cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export ROS_LOG_DIR=/tmp/plan-safety-ros PYTHONNOUSERSITE=1 OPENBLAS_NUM_THREADS=1
export LIBGL_ALWAYS_SOFTWARE=1 GALLIUM_DRIVER=llvmpipe QT_QPA_PLATFORM=xcb
ROS_DOMAIN_ID=162 python3 src/perception_sim/test/check_plan_history.py \
  /tmp/plan-safety-gui --gui --contact-audit
```

The log directory must be new. The held-carton variant adds `--single --hold-until-settled`. The independent persistent and blocked controls use `run_adaptive.py --scenario b --seed 31 --domain 159 --safety-audit` and `--scenario c` with a new output directory.
