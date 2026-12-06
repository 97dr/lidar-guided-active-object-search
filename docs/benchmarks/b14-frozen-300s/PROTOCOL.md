# Frozen release B14 paired benchmark

The previous 130 s protocol selected one predeclared replicate from each of four clutter levels. Its 12 trials remain historical and are excluded here. This batch uses all 20 configurations in the original manifest, with the original four clutter levels, five configurations per level, exact target pose, clutter seed and counts, recorded randomized scene classification, policy execution order and Gazebo seed. Both manifests are stored here. Explicit coordinates are sent only to the scenario launch and the independent evaluator for target error. The coordinator loads canonical static geometry. No dynamic test fixtures are injected.

All policies share the default hallway spawn, 48 observation attempts, a 300 s simulation deadline, a 540 s monotonic wall guard, a 125 s per-goal wall timeout, live constraints and navigation, same-goal recovery, adaptive replanning, opportunistic confirmation, contact auditing, and common Bayesian observation updates. Fixed follows the existing target-independent coverage sweep. Nearest ranks by reachable path cost. NBV uses the release likelihood model, weight 0.0008 per equivalent metre and turn-equivalent cost 0.20 m/rad. The same camera calibration model and 0.15 outside prior apply to all three. Four concurrent workers isolate each scenario's ROS domain and every run's Gazebo partition. Policies are sequential within a scenario. The evaluator wall watchdog is 590 s. The compatibility overlay was built solely from the staged release and source/install hashes are checked before launch. The renderer is llvmpipe with two worker threads and one OpenBLAS thread.

The batch reuses `run_phase4c.run`, its native evaluator, and the existing ROS launch. Run-level wall guards, terminal trial failures and worker errors are results. A manually interrupted run without a terminal result is retained under an `.interrupted-*` directory and restarted with the exact same inputs on resume. A terminal raw trace can be recovered without replay. Atomic per-trial JSON checkpoints are consolidated into CSV and JSONL after each trial. The wrapper does not write into the release candidate.

## Execution and resume

From the repository root, build the two packages as in [Installation](../../INSTALL.md) and source a matching **isolated** install overlay. The portable wrapper uses the exact original manifest and validates staged source and installed file hashes before starting. The original runner is retained as `batch.original.py` alongside the portable entry point.

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export B14_OVERLAY="$PWD/install"
export B14_OUTPUT="$PWD/artifacts/b14-frozen-300s-rerun"
export PYTHONDONTWRITEBYTECODE=1 PYTHONNOUSERSITE=1 OPENBLAS_NUM_THREADS=1 LP_NUM_THREADS=2
export LIBGL_ALWAYS_SOFTWARE=1 GALLIUM_DRIVER=llvmpipe QT_QPA_PLATFORM=xcb
export ROS_LOG_DIR=/tmp/b14-release-benchmark-ros

python3 -B docs/benchmarks/b14-frozen-300s/batch.py --freeze
python3 -u docs/benchmarks/b14-frozen-300s/batch.py
python3 docs/benchmarks/b14-frozen-300s/analyze.py --root "$B14_OUTPUT"
python3 docs/benchmarks/b14-frozen-300s/report.py --root "$B14_OUTPUT"
```

Run the same batch command to resume after the previous process exits. Atomic per-trial checkpoints and the batch lock prevent result replacement. A new run writes to `B14_OUTPUT` and leaves the published evidence intact. Geometry and physics seeds are fixed. ROS callback scheduling can vary on replay.

## Measurement conventions

Confirmation time is elapsed simulation time from the start of the initial observation. Actual distance integrates native Gazebo XY samples over the evaluated search. Navigation failures are rejected or failed goals, and scoped cancellations are distinct. The evaluator counts successful same-goal replans from `path_replanned` and LiDAR-driven goal changes from `obstacle_viewpoint_reselection`. Contact samples count native non-floor collision pairs without collapsing an interval of repeated contact samples into separate incidents. Empty or missing telemetry is not proof of zero contact. Per-trial decision latency is a median, localization error is time-aligned map XY versus Gazebo truth, and target position error compares the confirmed estimate to the configured marker center. Rooms visited are ground-truth traversal regions and can include passages without an observation. A geometric observability category describes the recorded lattice model, not actual visibility from every continuous pose.

The pre-run estimate was 75–110 wall minutes for four workers if most trials use the deadline, based on prior headless speed and contention. The estimate is independent of search outcomes.
