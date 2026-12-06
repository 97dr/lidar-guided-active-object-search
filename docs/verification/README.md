# Release validation

The candidate was built in a fresh output tree using `colcon build --base-paths src` with only the ROS Jazzy underlay sourced. Both packages finished. The complete pytest suite passed 50 tests against the staged install. Rosdep reported that all declared dependencies were satisfied on the verification host. This checks an installed WSL2 system rather than a fresh operating-system provision.

The staged B14 headless smoke launch used an absent target, a one-view budget and a 20 s simulation deadline. The bridge and nodes initialized, built the visibility cache, adjudicated a valid initial negative from eight frames, and terminated at the one-view budget without confirmation. The prior demo and benchmark outcomes remain historical measurements. See [build](build.log), [regression](tests.log), [rosdep](rosdep.log), [versions](environment.txt), and [smoke decisions](smoke-decisions.jsonl).

Release text and the single historical Git commit were screened for recognizable credentials including private keys, cloud tokens and common GitHub/API token formats. No matches were found. These were pattern checks, without a guarantee that arbitrary secrets are absent. Host-specific workspace paths were replaced in copies of text evidence. The intentional GitHub noreply maintainer address remains in package metadata. The candidate excludes the original Git objects and author history. Gazebo and ROS logs may include simulator warnings and routine shutdown messages.

The SDF model URIs and referenced Collada image paths resolved locally. The original asset attribution and license are retained. [Largest files by size](large-files.tsv)
