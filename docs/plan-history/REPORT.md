# Persistent LiDAR replan history

B14 RViz now has independent displays for the original path (orange dashed), historical replans (purple dashed), the latest valid replan (thick green), the current navigation path, and the executed trajectory (blue). Unexpected obstacle returns remain red and live LiDAR remains cyan. The labels and traces come from the actual navigator.

`AdaptiveMarkers` publishes P0 once. `Navigator.receive_goal` uses the first dispatched static route, or computes a static reference for that same start and goal if the first active route already includes live constraints. Each obstacle recovery reserves a new ID before trying to replan. A successful attempt becomes the latest green trace and moves the previous successful path into the purple history. Failed attempts retain their IDs and outcomes in the log. They produce no line because no path was accepted. The current route still receives ordinary dispatches on `/navigation/path`. Those dispatches never push a path into the replan history. The coordinator logs `obstacle_viewpoint_reselection` separately with original and replacement viewpoint IDs. Each regular search decision identifies its navigation goal and transition type.

Set `visible_replan_history:=5` to change the default five older lines. The history marker array republishes its full visible set and removes markers that leave that set. Opacity falls with age. The display cap does not truncate JSONL. Set `adaptive_event_log:=/absolute/new/path.jsonl` to choose the JSONL output. By default the navigator prints a unique temporary log path. Event records include goal ID, plan ID, simulator timestamp, points, route lengths, computation and recovery latency, and outcome where applicable. After explicit reset the log still contains the previous records plus the reset event. Use the following service once the current goal finishes or is canceled.

```bash
ros2 service call /navigation/reset_plan_history std_srvs/srv/Trigger '{}'
```

The underlying one-replan-per-goal safety policy, search policy, localization and perception are unchanged. The controlled test issues three regular navigation goals with two successively introduced and removed physical cartons. The navigator independently detects both obstacles and produces two real replans on different goals. A late ROS subscriber checks that the original, history and latest markers are available after the third goal. The separate C fixture exercises obstacle-triggered viewpoint reselection. It rejected 314 and selected 323 at simulation time 36.58 s without publishing a successful replan. C decisions (private archive: `reselection/decisions.jsonl`) · C navigation events (private archive: `reselection/navigation.jsonl`)

| Recorded path | Goal | Plan length | A* time |
| --- | ---: | ---: | ---: |
| P0 | 1 | 2.447 m | 0.74 ms |
| P1 | 1 | 1.698 m | 0.44 ms |
| P2 | 2 | 1.640 m | 1.08 ms |
| Unobstructed final dispatch | 3 | 1.484 m | 0.65 ms |

These measurements are from the first successful GUI-enabled pass. All three goals succeeded. A late subscriber received P0, purple history ID 1 and latest valid P2 after the third goal. Plan log (private archive: `verified/plans.jsonl`) · Subscriber evidence (private archive: `verified/verification.json`)

## Reproduce

```bash
cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select perception_sim active_lidar_search
source install/setup.bash
export ROS_LOG_DIR=/tmp/plan-history-ros PYTHONNOUSERSITE=1 OPENBLAS_NUM_THREADS=1
export LIBGL_ALWAYS_SOFTWARE=1 GALLIUM_DRIVER=llvmpipe QT_QPA_PLATFORM=xcb
ROS_DOMAIN_ID=155 python3 src/perception_sim/test/check_plan_history.py /tmp/plan-history-demo --gui
```

The final GUI run also produced P1 and P2 and reached the third goal. RViz initialized OpenGL and the ROS graph showed its active subscriptions to P0, historical paths, latest replan and trajectory. The current route display starts disabled and can be toggled through the RViz display list. A late subscriber received all three persistent path layers. The reset service subsequently cleared those layers and appended the reset event while preserving the earlier JSONL records. WSLg returned an X11 image-capture error, so no screenshot was obtained and pixel appearance was not independently verified. Final GUI checks (private archive: `rviz-check/verification.json`) · Final planner and reset events (private archive: `rviz-check/plans.jsonl`) · GUI log (private archive: `rviz-check/launch.log`)

Both ROS packages built successfully and 50 regression tests passed, including display-cap, opacity, stale-marker deletion and reset checks. Build (private archive: `build.log`) · Regression results (private archive: `regression.log`)
