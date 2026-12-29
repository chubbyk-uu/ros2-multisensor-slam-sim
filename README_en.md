# ROS 2 Multi-Sensor SLAM Simulation

[简体中文](README.md) | **English**

[![ROS 2 Jazzy](https://img.shields.io/badge/ROS%202-Jazzy-22314E?logo=ros&logoColor=white)](https://docs.ros.org/en/jazzy/)
[![Gazebo Harmonic](https://img.shields.io/badge/Gazebo-Harmonic%20(Sim%208)-F58113?logo=gazebo&logoColor=white)](https://gazebosim.org/)
[![Ubuntu 24.04](https://img.shields.io/badge/Ubuntu-24.04%20%2F%20WSL2-E95420?logo=ubuntu&logoColor=white)](docs/getting-started.md)
[![C++17](https://img.shields.io/badge/C%2B%2B-17-00599C?logo=cplusplus&logoColor=white)](docs/architecture.md)
[![License: GPL v3](https://img.shields.io/badge/License-GPLv3-blue.svg)](LICENSE)

A multi-sensor SLAM, Nav2 navigation, and autonomous exploration simulation workspace for a differential-drive robot built on **ROS 2 Jazzy** and **Gazebo Harmonic**.

The project provides **2D LiDAR**, **3D LiDAR**, and **RGB-D** mapping and navigation pipelines on a shared robot model and sensor contract. It benchmarks **custom C++17 2D/3D SLAM** implementations side-by-side against established baselines (**SLAM Toolbox**, **AMCL**, **RTAB-Map**, and **MOLA**) using reproducible rosbag replays, randomized multi-world exploration campaigns, and fault-injection regression suites.

| Differential-Drive Robot in Gazebo | Mapping, Costmaps & Nav2 Status in RViz |
| :---: | :---: |
| ![Differential-drive robot and indoor SLAM test environment in Gazebo](docs/images/gazebo-simulation.png) | ![Map, laser scan, costmaps, and Nav2 status in RViz](docs/images/nav2-navigation.png) |

---

## Key Features

- **Unified Multi-Sensor Simulation Base**: Fuses wheel odometry with 100 Hz IMU yaw-rate via a 2D `robot_localization` EKF by default; supports mutually exclusive 2D/3D LiDAR robot variants and an orthogonal RGB-D camera option.
- **Custom C++17 2D & 3D SLAM**:
  - **2D SLAM**: Correlative scan matching, degeneracy/observability handling, keyframe local submaps, background loop closure, Ceres pose-graph optimization, and raycast occupancy map reconstruction.
  - **3D SLAM**: GICP scan-to-local-map frontend, Scan Context + GICP loop verification, background SE(2) pose graph, height-aware 2D occupancy projection, and v5 snapshot save/resume with read-only global relocalization.
- **Comparable Baselines on Identical Inputs**: Integrates SLAM Toolbox, AMCL, RTAB-Map (3D LiDAR & RGB-D), and MOLA (3D LiDAR-only odometry) for apples-to-apples evaluation on the same sensor streams.
- **Nav2 Navigation, Relocalization & Autonomous Exploration**: Supports navigation on saved maps, kidnapped-robot recovery (halt, relocalize, and automatically resume the active Nav2 goal), dynamic obstacle detouring, blocked-road safety stopping, and multi-world frontier exploration.
- **Reproducible Verification Suite**: Combines unit/lint tests, fixed rosbag replays, randomized-spawn Gazebo campaigns, and Nav2 startup/runtime fault injection.

## Verified Highlights

All figures below come from archived JSON test reports in the repository. See the [Acceptance Records](docs/acceptance.md) and [Performance & Calibration](docs/performance.md) docs for full thresholds and reproduction commands.

| Benchmark / Verification | Key Result | Details |
| --- | --- | --- |
| 3D Fixed-Bag Comparison (6 runs each, loops on) | Custom 3D median position RMSE `0.0113 m` vs RTAB-Map `0.0325 m` (raw odom `0.1596 m`); final RSS `53.7%` of RTAB-Map | [Performance](docs/performance.md#固定包自研与-rtab-map-对照) |
| Saved-Map Localization & Kidnapped Robot | `9/9` passed on unseen poses across 3 worlds; relocalized in ~`1.10 s` after an `8.11 m` mid-navigation teleport and resumed the original Nav2 goal; stays safely halted in identical twin rooms | [Acceptance](docs/acceptance.md#已有地图定位) |
| Frontier Exploration (Random Safe Spawns) | `5/5 ACCEPTED` in each of `structured_loop_3d`, `slam_world`, and `large_warehouse`; Nav2 fault injections cleanly classified as `INFRA_UNSTABLE` | [Acceptance](docs/acceptance.md#frontier-exploration) |
| RGB-D Visual SLAM + 3D LiDAR Avoidance | `134` visual loop closures across 2 online laps; position RMSE `0.093 m`, endpoint error `0.031 m`, P95 processing `64.7 ms`; passed close-range sudden obstacle regression | [Acceptance](docs/acceptance.md#rtab-map-rgb-d-在线基线) |
| Dynamic Obstacle & Blocked-Road Safety | `0.321 m` clearance with zero collisions during 3D dynamic detour; both 2D and 3D blocked-road scenarios reliably report `NO_VALID_PATH` and stop within ~30 s | [Acceptance](docs/acceptance.md#动态障碍与完全封路) |

## Installation

**Requirements**: **Ubuntu 24.04**, **ROS 2 Jazzy**, and **Gazebo Harmonic (Gazebo Sim 8)**. **WSL2** with working graphics drivers is also supported.

```bash
git clone https://github.com/chubbyk-uu/ros2-multisensor-slam-sim.git
cd ros2-multisensor-slam-sim

export SLAM_WS="$PWD"
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install \
  --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo
source install/setup.bash
```

Before running RTAB-Map or MOLA examples, install the corresponding ROS 2 packages (e.g., `ros-jazzy-rtabmap-ros`, `ros-jazzy-mola-lidar-odometry`). See [Getting Started](docs/getting-started.md) for the full dependency list, WSL2 setup (including the RTAB-Map TF clock patch), and initial smoke checks.

## Quick Start

> [!IMPORTANT]
> Run **only one** full simulation launch at a time. Before switching to another workflow, press `Ctrl+C` once in the active terminal and wait for all processes to exit cleanly.

```bash
# 1. 2D LiDAR mapping (open a second terminal for keyboard teleop)
ros2 launch slam_robot_bringup mapping_simulation.launch.py

# 2. RTAB-Map 3D LiDAR online mapping
ros2 launch slam_robot_slam_3d rtabmap_3d_simulation.launch.py

# 3. RTAB-Map RGB-D visual mapping (wheel + IMU odometry)
ros2 launch slam_robot_slam_3d rtabmap_rgbd_simulation.launch.py

# 4. RTAB-Map RGB-D mapping + 3D LiDAR obstacle avoidance (click goals in RViz)
ros2 launch slam_robot_slam_3d rtabmap_rgbd_navigation_simulation.launch.py

# 5. Custom 3D LiDAR autonomous exploration with snapshot saving (use a fresh filename)
ros2 launch slam_robot_slam_3d custom_3d_exploration_simulation.launch.py \
  snapshot_path:="$HOME/.ros/slam_world-v5.snapshot"
```

- New to mapping? Start with [Keyboard Teleop](docs/2d-workflows.md#键盘驾驶).
- After autonomous exploration, wait until the terminal confirms the snapshot has been saved before exiting. Next time, [reload the snapshot directly for read-only navigation or resumed mapping](docs/3d-workflows.md#自研快照保存与恢复) without re-exploring.

## Supported Workflows

| Goal | Recommended Stack & Guide |
| --- | --- |
| 2D LiDAR mapping & navigation | Map with SLAM Toolbox or custom 2D SLAM, save YAML/PGM, then localize with AMCL and navigate with Nav2. [2D Workflows](docs/2d-workflows.md) |
| 3D LiDAR online mapping & navigation | Use RTAB-Map or custom 3D SLAM; Nav2 plans on the 2D projected map and avoids obstacles using live 3D point clouds. [3D Workflows](docs/3d-workflows.md) |
| Relocalize on an existing map | Use [AMCL](docs/2d-workflows.md#amcl-与-nav2-导航) for 2D; custom 3D supports resuming from the last pose, RViz initial pose, or [global relocalization](docs/3d-workflows.md#快照重定位). |
| Autonomous exploration | [Frontier Exploration](docs/3d-workflows.md#自主-frontier-exploration) selects goals along known/unknown boundaries from either a fixed start or randomized safe spawns. |
| Visual SLAM + LiDAR avoidance | RTAB-Map uses RGB-D + odometry for mapping and localization; 3D LiDAR feeds only the Nav2 obstacle layers and collision monitor. [Launch Guide](docs/3d-workflows.md#rtab-map--nav2-在线导航) |

**Key System Invariants**:
- Wheel + IMU 2D EKF odometry (`odometry_mode:=wheel_imu`) is enabled by default; 2D and 3D LiDAR variants are mutually exclusive.
- Only one node may publish the `map -> odom` transform at any time.
- Simulation ground truth (`/ground_truth/odom`) is strictly restricted to automated testing and scoring and never feeds SLAM, EKF, or navigation.
- See [Architecture](docs/architecture.md) and [Project Status](docs/status.md) for data flows, the complete TF tree, and scope boundaries.

## Repository Structure

| Path | Responsibility |
| --- | --- |
| [`src/slam_robot_description`](src/slam_robot_description/README.md) | Differential-drive robot Xacro/URDF models, sensor definitions, and display configs |
| [`src/slam_robot_gazebo`](src/slam_robot_gazebo/README.md) | Gazebo Sim worlds, ROS–Gazebo bridges, covariance adapter, and safe random spawn sampler |
| [`src/slam_robot_bringup`](src/slam_robot_bringup/README.md) | Top-level launch files for 2D mapping, localization, navigation, custom SLAM, and regressions |
| [`src/slam_robot_slam`](src/slam_robot_slam/README.md) | SLAM Toolbox configuration, custom C++17 2D SLAM, rosbag tooling, and unit tests |
| [`src/slam_robot_slam_3d`](src/slam_robot_slam_3d/README.md) | Custom C++17 3D SLAM, v5 snapshots & relocalization, RTAB-Map/MOLA integration, and regressions |
| [`src/slam_robot_navigation`](src/slam_robot_navigation/README.md) | AMCL, Nav2, online-SLAM navigation, relocalization pause/resume, and Frontier Exploration |
| [`docs/`](docs/README.md) | Guides, architecture, benchmarks, acceptance records, and troubleshooting |
| `tools/` | Relocalization/twin-room regression scripts, navigation recovery tests, and WSL2 RTAB-Map clock patch |

## Testing & Verification

Run the package unit tests, pytest suites, and linters first:

```bash
colcon test && colcon test-result --all
```

Beyond unit tests, the workspace validates full pipelines through four layers:
- **Fixed rosbag replay**: Benchmarks trajectory accuracy, loop closures, and map quality across algorithms on identical sensor inputs ([Datasets](docs/datasets.md)).
- **Multi-run live Gazebo campaigns**: Repeats autonomous exploration across varied spawns while separating algorithm failures from infrastructure instability; campaigns with insufficient valid runs are not accepted.
- **Fault injection**: Verifies that Nav2 startup or runtime failures are reported cleanly rather than misclassified as exploration completion.
- **Map & snapshot persistence checks**: Reloads saved maps/snapshots to verify integrity, localization accuracy, and that read-only navigation never mutates snapshots.

See [Acceptance Records](docs/acceptance.md) and [Verification Methodology](docs/methodology.md) for thresholds and experimental design.

## Documentation

> [!NOTE]
> Detailed documentation under `docs/` and package-level READMEs are currently written in Simplified Chinese.

Browse the full [Documentation Index](docs/README.md) or jump directly to:

- [Getting Started](docs/getting-started.md) — Dependencies, build instructions, WSL2 setup, and initial checks
- [2D Workflows](docs/2d-workflows.md) | [3D Workflows](docs/3d-workflows.md) — Mapping, localization, navigation, and exploration commands
- [Architecture](docs/architecture.md) | [Project Status](docs/status.md) | [Roadmap](plan.md) — Interfaces, completed milestones, and scope boundaries
- [Troubleshooting](docs/troubleshooting.md) | [Engineering Incidents](docs/incidents.md) — Operational debugging and root-cause writeups

> [!TIP]
> If RTAB-Map stops updating TF on WSL2, see the [RTAB-Map TF Clock Patch for WSL2](docs/getting-started.md#wsl2-下-rtab-map-的-tf-时钟修复).
> For close-range sudden obstacle handling during RGB-D navigation, see the [Structured Corridor Obstacle Timing A/B Test](docs/acceptance.md#结构化走廊障碍注入时机-ab).

## Future Improvements

- [ ] Extend the [symmetric twin-room evaluation](docs/acceptance.md#两个房间看起来一样怎么办) to post-mapping environment changes and similar multi-floor layouts. Custom 3D currently searches pose in a single plane and requires a [manual initial pose](docs/3d-workflows.md#快照重定位) when ambiguous.
- [ ] Serialize keyframes, constraints, and the pose graph in custom 2D SLAM so mapping can be resumed; currently only YAML/PGM maps for AMCL/Nav2 are exported ([Custom 2D Map Saving](docs/2d-workflows.md#保存自研地图并交给-nav2)).
- [ ] Persist discovered roadblocks in Nav2 costmaps; currently the planner may re-select a blocked corridor once the obstacle leaves LiDAR range ([Blocked-Road Incident](docs/incidents.md#代价地图会忘记看不见的封路)).
- [ ] Investigate occasional Gazebo segmentation faults during shutdown after test completion and snapshot saving ([Known External Boundaries](docs/incidents.md#已知外部边界)).
- [ ] Support safe random spawn sampling across multiple floors; sampling is currently single-floor only ([Spawn Rules](docs/3d-workflows.md#自主-frontier-exploration)).

## License

This project is licensed under the [GNU General Public License v3.0 (GPL-3.0)](LICENSE).
