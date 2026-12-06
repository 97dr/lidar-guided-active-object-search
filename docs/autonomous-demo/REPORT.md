# Full autonomous B14 presentation demo

The runner starts the existing multi-room search launch and collects ROS messages, navigation events, and native Gazebo rover contacts. Each run uses a fresh ROS domain and Gazebo partition. The target and clutter seeds go to scenario generation. The twelve randomized obstacles at clutter level 3 are present from simulation startup and stay in place throughout the search. The navigation maps and visibility cache use the canonical B14 world. The collector makes no navigation requests and does not spawn or remove objects.

## Reproduce

```bash
cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export ROS_LOG_DIR=/tmp/autonomous-demo-ros PYTHONNOUSERSITE=1 OPENBLAS_NUM_THREADS=1
export LIBGL_ALWAYS_SOFTWARE=1 GALLIUM_DRIVER=llvmpipe QT_QPA_PLATFORM=xcb
python3 src/perception_sim/test/run_autonomous_demo.py /tmp/b14-autonomous-demo \
  --target-seed 477 --clutter-seed 280 --clutter-level 3 \
  --sim-seed 31 --domain 180 --seconds 310 --rviz-only
```

Use a new output directory. The script writes the expanded launch command and arguments to `protocol.json`. It closes its own simulation after recording the terminal outcome and capturing the final GUI. To watch a run without the evaluator, use the command in `protocol.json` with fresh output paths.

## Verified presentation run

Gazebo ran headless with RViz open. The robot traveled 14.540 m and confirmed the target opportunistically 191.958 simulation seconds after search start. It selected 13 navigation goals, reached ten, logged two navigation failures, and interrupted the last goal for successful RGB-D verification. Native Gazebo recorded zero non-floor rover contact samples. Simulation achieved 0.940 real-time factor. [Decisions](rviz-477/decisions.jsonl) · [Plan events](rviz-477/plans.jsonl) · [Contacts](rviz-477/contacts.json) · [Expanded launch](rviz-477/protocol.json)

The robot rejected viewpoint 337 at simulation time 178.160 s and selected viewpoint 345 at 179.046 s. On the later route to viewpoint 432, the navigator requested a stop at 182.818 s and recorded the settled stop 0.306 simulation seconds later. It then published P2, which changed the remaining plan from 2.986 m to 2.867 m with 34.9 ms of path computation. The target was confirmed at simulation time 192.544 s after the robot settled.

After search completion, a new subscriber received 44 points for dashed orange P0 and four points for green P2. P2 matched the logged replacement path point for point. RViz subscribed to all three persistence topics. P1 was rejected without producing a valid path, so the purple history was empty in this run. [Marker audit](rviz-477/display-verification.json) · [RViz at completion](rviz-477/rviz.jpg)

To open the Gazebo window as well, replace `--rviz-only` with `--gui` and use a new output directory. Two runs with both windows open confirmed the same target with zero non-floor contacts. Each rejected viewpoint 337 and reselected 345, then continued without a valid in-motion replacement path. The exact recovery sequence varied across runs, so a green path is not guaranteed on every replay. [First full-GUI run](gui-477/decisions.jsonl) · [Second full-GUI run](gui-477-repeat/decisions.jsonl) · [Gazebo screenshot](gui-477/gazebo.jpg)

## Recorded headless run

The autonomous run confirmed the target after 142.522 simulation seconds and 10.739 m of travel from the first decision, measured from Gazebo pose samples. It logged 12 observation attempts, 11 selected navigation goals, six reached goals, three failed goals and two opportunistic interruptions. The rover contact sensors recorded zero non-floor contact samples. The wheels and rear support continuously reported expected contacts with the slab and rug. [Decisions](s477/decisions.jsonl) · [Native contacts](s477/contacts.json) · [Expanded launch](s477/protocol.json)

| Simulation time | Recorded event |
| ---: | --- |
| 116.280 s | Navigation requested a stop for P1 while pursuing viewpoint 337 |
| 119.204 s | Live planner rejected P1 because the goal lacked clearance |
| 120.152 s | NBV reselected viewpoint 345 |
| 125.698 s | Navigation requested a stop for P2 on a later goal toward viewpoint 432 |
| 126.072 s | Navigation reported settled and dispatched P2. Path length changed from 2.931 m to 2.990 m. Planning took 54.5 ms |
| 133.880 s | An RGB-D detection interrupted that goal. Settled verification was unconfirmed and search resumed |
| 143.062 s | Another opportunity verified the target after stopping and terminated the search |

P1 was an attempted replan without a valid replacement path. P2 was the one valid in-motion replan. A purple historical path requires at least two valid replans in one run. Normal NBV goal changes did not count as replans. [Planner events](s477/plans.jsonl)

As an evaluation-only check, the nearby scan residuals at both stops aligned with the randomized storage bin. Five residual points at P1 and four at P2 were within 8 cm of the bin footprint and within 70 cm of the corresponding stop position. The coordinator graph exposes the camera observer, localization, LiDAR and navigation interfaces. The simulator world pose stream was used by the separate recorder for travel distance. [Coordinator ROS graph](s477/graph.json)

The seeds were screened for presentation. The runs are unsuitable for estimating policy effectiveness or repeatability rates. ROS callback and Gazebo timing can change the precise sequence under GUI load.

All 50 regression tests passed. Source changes are confined to the demonstration runner and passive evaluator. [Test output](regression-final.log)
