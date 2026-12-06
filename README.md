# LiDAR-Guided Active Object Search in Partially Known Residential Environments

A simulated indoor rover uses live 2D LiDAR, a known floor plan, and a probability distribution over possible target locations to decide where to look next. The task is to find a marked remote control in a furnished apartment with clutter absent from the robot’s maps. The engineering question is how a new scan changes the next viewpoint or the route to it while the robot is already moving.

## Project Demo

Autonomous object search in a 140 m² residential environment with randomized obstacles, LiDAR-guided path replanning, and RGB-D target confirmation.

**Demo video (82 seconds):**


https://github.com/user-attachments/assets/fc8461eb-a59d-41df-a3d6-414eca37530b



## What the system does

- Localizes against a static LiDAR-height occupancy map using wheel odometry as the local motion prior.
- Scores reachable observation poses by expected detection probability and obstacle-aware travel cost. Fixed-route and nearest-unvisited policies share the navigation and observation interfaces.
- Uses live scan residuals to avoid unmodeled clutter, stop and replan, or select a new viewpoint when the original goal is blocked.
- Confirms a target by combining synchronized RGB-D measurements and capture-time transforms. Fresh detections during motion can trigger a stop and a second, stationary verification.
- Retains the original and replacement paths in RViz and records navigation, belief, and contact evidence separately.

## Architecture

```mermaid
flowchart LR
    W["Gazebo Harmonic: apartment, rover, sensors"]
    B["ros_gz_bridge"]
    N["Navigator: localization, A*, stopping and recovery"]
    O["Target observer: RGB-D and capture-time TF"]
    S["Active search: visibility, belief and viewpoint scoring"]
    M["Known collision and LiDAR-height maps"]
    V["RViz and decision logs"]
    E["Independent evaluator: Gazebo pose and contacts"]
    W --> B
    B -->|scan and odometry| N
    B -->|RGB, depth, CameraInfo| O
    B -->|scan and simulation clock| S
    M --> N
    M --> S
    N -->|pose, goal ID and status| S
    O -->|stamped position and observation status| S
    S -->|viewpoint goal or scoped cancel| N
    N -->|velocity command through bridge| W
    N --> V
    S --> V
    O --> V
    W --> E
```

The original 7.6 × 6.4 m open-plan apartment (A), 10 × 8 m multi-room variant (B), and 14 × 10 m apartment (B14) share the differential-drive rover. B14 has four rooms and a hallway. It uses a 360-sample, 360° planar LiDAR and aligned 320 × 240 RGB-D. Both sensors are configured for 10 Hz. The RGB-D sensor has a 70° horizontal FOV and a 0.15–6.0 m depth clip range. Planning uses the camera geometry and a conservative detection model with a shorter range. [B14 world and sensor definitions](src/perception_sim/worlds/multiroom14_residential.sdf)

A static map makes route feasibility tractable without an exploration or SLAM subsystem. Separate collision and LiDAR-height maps let the rover plan around low furniture while matching scans against what the sensor can see. B14 starts with 2,014 spatial target hypotheses, an outside/absent state, and 552 observation poses. Rays into known furniture are modeled in 3D. Live LiDAR adds short local constraints around measured returns because a planar scan cannot describe an entire 3D occluder.

For a valid settled negative observation at viewpoint v, each belief mass is multiplied by `1 − q_i(v)` and renormalized. Here `q_i(v)` is the modeled detection probability at hypothesis i, including FOV and occlusion. Missing, stale, and invalid data do not reduce belief. NBV ranks candidate views by `sum_i b_i q_i(v) − λ C(v)`, where `C` is obstacle-aware path length with an equivalent distance for heading change. This score measures expected detection minus travel penalty. RGB-D uses a two-color marker and robust depth back-projection to isolate the search and navigation problem from general object recognition. [Technical guide](docs/TECHNICAL_GUIDE.md)

## Install and try it

The verified platform is Ubuntu 24.04 / WSL2 with WSLg, ROS 2 Jazzy, and Gazebo Harmonic. Follow the [installation and verification instructions](docs/INSTALL.md), then from this repository root run:

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export ROS_LOG_DIR=/tmp/autonomous-demo-ros PYTHONNOUSERSITE=1 OPENBLAS_NUM_THREADS=1
export LIBGL_ALWAYS_SOFTWARE=1 GALLIUM_DRIVER=llvmpipe QT_QPA_PLATFORM=xcb
python3 src/perception_sim/test/run_autonomous_demo.py /tmp/b14-rviz   --target-seed 477 --clutter-seed 280 --clutter-level 3   --sim-seed 31 --domain 180 --seconds 310 --rviz-only
```

Run with both Gazebo and RViz visible:

```bash
python3 src/perception_sim/test/run_autonomous_demo.py /tmp/b14-gui   --target-seed 477 --clutter-seed 280 --clutter-level 3   --sim-seed 31 --domain 180 --seconds 310 --gui
```

Use a fresh output directory and an unused ROS domain per concurrent trial. The wrapper turns on live viewpoint constraints, navigation and recovery, Bayesian updates, opportunistic confirmation, contact auditing and persistent path-history logging. It uses the standard autonomous launch and stops its own processes after writing the terminal logs. [Demo report and logs](docs/autonomous-demo/REPORT.md)

## Registered B14 frozen-release benchmark

All 60 headless trials used the original 20 held-out configurations, with five scenarios per clutter level. Each scenario was run once per policy with identical target pose, clutter seed, initial pose, Gazebo seed, sensor and recovery settings. The common budget was 48 viewpoint attempts and 300 simulation seconds. [Protocol](docs/benchmarks/b14-frozen-300s/PROTOCOL.md) · [Frozen manifest](docs/benchmarks/b14-frozen-300s/manifest.json) · [Trial CSV](docs/benchmarks/b14-frozen-300s/results.csv)

| Policy | Confirmed | 95% Wilson interval | Median travel, all trials | Median time / travel, confirmed only |
|---|---:|---:|---:|---:|
| Fixed Route | 9/20 (45%) | 25.8–65.8% | 26.92 m | 138.55 s / 13.63 m |
| Nearest Viewpoint | 1/20 (5%) | 0.9–23.6% | 4.44 m | 238.34 s / 4.43 m |
| Bayesian NBV | 12/20 (60%) | 38.7–78.1% | 21.13 m | 127.10 s / 9.88 m |

![Confirmation rate, clutter strata, and cumulative confirmation at 60–300 simulation seconds](docs/benchmarks/b14-frozen-300s/analysis/success.png)

NBV confirmed all nine targets that Fixed confirmed and three additional targets. On those nine shared successes, the median paired NBV-minus-Fixed differences were −97.38 simulation seconds and −8.73 m. The three discordant success pairs give exact two-sided p = 0.25. This set does not establish statistically significant superiority over Fixed. At clutter level 3 both finished at 2/5. Nearest visited exactly one non-hallway room per trial and exhausted the view budget on 19 misses. Its short all-trial travel reflects limited exploration in this benchmark. [Paired outcomes](docs/benchmarks/b14-frozen-300s/analysis/paired-scenarios.csv) · [Full report](docs/benchmarks/b14-frozen-300s/REPORT.md)

Median trial decision latency was 14.69 ms for Fixed, 8.81 ms for Nearest and 77.30 ms for NBV. Median real-time factor was approximately 0.998 for each. The native Gazebo audit recorded zero non-floor rover contacts in all 60 trials. Fixed logged three valid same-goal replans and two obstacle-driven viewpoint reselections. NBV logged one reselection. These safety results cover the recorded simulations. [Analytical summary](docs/benchmarks/b14-frozen-300s/analysis/summary.json) · [Overhead figure](docs/benchmarks/b14-frozen-300s/analysis/overhead.svg)

### Historical results

The original B14 130-second exploratory subset used 16 viewpoints and earlier software. Fixed confirmed 1/4, Nearest 0/4 and NBV 1/4. Environment A’s separate 12-configuration comparison returned 2/12, 7/12 and 8/12 respectively, with six absent controls and no false confirmations. These results remain separate from the 300-second table. [Historical B14 CSV](docs/phase56/heldout/results.csv) · [Environment A CSV](docs/phase5/benchmark.csv) · [Experiment index](docs/EXPERIMENTS.md)

### Screened presentation demonstration

The seed 477 / clutter 280 presentation run confirmed the target after 191.958 simulation seconds and 14.54 m, with one valid same-goal replan, one obstacle-driven viewpoint reselection and zero recorded non-floor contacts. This scenario was selected for demonstration. Its timing and recovery sequence can vary on replay. [Demo protocol and logs](docs/autonomous-demo/REPORT.md)

## Limitations and next questions

Validation is simulation-only. The layout and sensor calibration are known, and the target has a designed marker. The camera can miss small, angled, or occluded markers. Scan matching can degrade in repetitive geometry or when clutter obscures the prior. Obstacles outside the planar scan can evade the live safety check. The grid and tabletop hypothesis sampling trade spatial precision for bounded planning cost. Ground truth is available to scenario generation and evaluation only. The [isolation audit](docs/ground-truth-audit/REPORT.md) documents the tested scope. Each clutter level has five scenarios, and clutter level varies alongside target geometry and observability. Repeated seeds and physical-platform tests are needed to establish repeatability and external validity.

## Acknowledgments and licensing

Textured apartment assets come from AWS RoboMaker Small House World. See [Third-party notices](THIRD_PARTY_NOTICES.md) for provenance and the bundled upstream terms. The owner has yet to select a license for the project’s original source.
