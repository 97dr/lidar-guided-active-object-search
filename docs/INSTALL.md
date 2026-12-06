# Installation and verification

Use Ubuntu 24.04 (native or WSL2 with WSLg), Python 3.12, ROS 2 Jazzy, and the Harmonic vendor packages distributed with Jazzy. Configure the ROS apt repository and install Jazzy Desktop using the official instructions. [ROS Jazzy installation](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html) · [Gazebo ROS compatibility](https://gazebosim.org/docs/harmonic/ros_installation/)

From the repository root:

```bash
sudo apt update
sudo apt install ros-jazzy-desktop ros-jazzy-ros-gz python3-colcon-common-extensions   python3-rosdep python3-pytest python3-pil python3-protobuf python3-matplotlib   x11-utils
source /opt/ros/jazzy/setup.bash

# Run sudo rosdep init once on a machine with no rosdep configuration.
rosdep update
rosdep install --from-paths src --ignore-src --rosdistro jazzy -r -y
colcon build --base-paths src --symlink-install
source install/setup.bash
PYTHONNOUSERSITE=1 OPENBLAS_NUM_THREADS=1 python3 -m pytest -q src
```

The evaluator imports `gz.transport13` and `gz.msgs10` from the Jazzy vendor environment. Use system Python with the sourced overlay. Pillow and X11 utilities support screenshot capture on X11/WSLg. Matplotlib is used by optional report tools. The native contact collector uses the Python protobuf implementation selected by the demo runner. All required world models, meshes, textures, and maps are local.

Smoke-check the package resolution and launch arguments:

```bash
ros2 pkg prefix perception_sim
ros2 pkg prefix active_lidar_search
ros2 launch perception_sim multiroom_search.launch.py --show-args
ros2 launch active_lidar_search search.launch.py
```

The last command runs the earlier cylindrical-target classroom baseline. Stop it before running the residential demo in the same ROS domain. On WSLg, the README’s software-rendering environment matches the measured demo. A display is needed for RViz or Gazebo GUI. Leave both display flags off for unattended benchmark runs.
