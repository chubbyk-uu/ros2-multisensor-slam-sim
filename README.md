# ROS 2 多传感器 SLAM 仿真

**简体中文** | [English](README_en.md)

[![ROS 2 Jazzy](https://img.shields.io/badge/ROS%202-Jazzy-22314E?logo=ros&logoColor=white)](https://docs.ros.org/en/jazzy/)
[![Gazebo Harmonic](https://img.shields.io/badge/Gazebo-Harmonic%20(Sim%208)-F58113?logo=gazebo&logoColor=white)](https://gazebosim.org/)
[![Ubuntu 24.04](https://img.shields.io/badge/Ubuntu-24.04%20%2F%20WSL2-E95420?logo=ubuntu&logoColor=white)](docs/getting-started.md)
[![C++17](https://img.shields.io/badge/C%2B%2B-17-00599C?logo=cplusplus&logoColor=white)](docs/architecture.md)
[![License: GPL v3](https://img.shields.io/badge/License-GPLv3-blue.svg)](LICENSE)

基于 **ROS 2 Jazzy** 和 **Gazebo Harmonic** 的差速轮式机器人多传感器 SLAM、Nav2 导航与自主探索仿真平台。

项目在同一套机器人模型与传感器契约上，集成 **2D 激光、3D 激光与 RGB-D** 三类建图与导航链路，将**自研 C++17 2D/3D SLAM** 与 **SLAM Toolbox、AMCL、RTAB-Map、MOLA** 等成熟基线置于相同条件下进行定量对比，并配套固定 rosbag 回放、多场景随机出生探索与故障注入回归测试。

| Gazebo 差速机器人与室内测试环境 | RViz 建图、代价地图与 Nav2 导航状态 |
| :---: | :---: |
| ![Gazebo 中的差速机器人和室内 SLAM 测试环境](docs/images/gazebo-simulation.png) | ![RViz 中的地图、激光、代价地图和导航状态](docs/images/nav2-navigation.png) |

---

## 核心特性

- **统一的多传感器仿真底座**：默认通过 `robot_localization` 二维 EKF 融合轮速与 100 Hz IMU 偏航角速度；支持互斥的 2D/3D LiDAR 机器人变体以及独立正交的 RGB-D 相机配置。
- **自研 C++17 2D / 3D SLAM 算法**：
  - **2D SLAM**：相关扫描匹配 + 退化可观性判断 + 关键帧局部子图 + 后台回环检测 + Ceres 位姿图优化 + 射线重放栅格重建。
  - **3D SLAM**：GICP scan-to-local-map 前端 + Scan Context 与 GICP 回环验证 + 后台 SE(2) 位姿图 + 高度感知二维投影 + v5 快照保存、续建与只读全局重定位。
- **成熟基线同台对照**：完整集成 SLAM Toolbox、AMCL、RTAB-Map（3D LiDAR / RGB-D）与 MOLA（3D 纯激光里程计），可在同一固定数据集上对比精度与资源开销。
- **Nav2 导航、重定位与自主探索**：支持已有地图定位、行驶中被搬移（kidnapped robot）后的自动停车—重定位—恢复原目标、动态障碍绕行与完全封路安全停机，以及跨多场景的 Frontier 自主探索。
- **可复现的工程验证体系**：覆盖单元测试、固定 rosbag 离线对比、多世界随机出生 campaign 与 Nav2 启动/运行期故障注入回归。

## 核心验证结果

以下指标均来自仓库内保存的实测结果 JSON，完整门限与复现命令见[验收记录](docs/acceptance.md)与[性能与标定](docs/performance.md)。

| 验证项目 | 关键结果 | 详情 |
| --- | --- | --- |
| 3D 固定数据集对照（开回环各 6 趟） | 自研 3D 中位位置 RMSE `0.0113 m` vs RTAB-Map `0.0325 m`（输入里程计 `0.1596 m`）；末态 RSS 为 RTAB-Map 的 `53.7%` | [性能与标定](docs/performance.md#固定包自研与-rtab-map-对照) |
| 已有地图定位与行驶中搬移 | 3 个场景 9 个独立起点 `9/9` 通过；行驶中搬移 `8.11 m` 后约 `1.10 s` 重新定位并自动恢复原 Nav2 目标；完全对称房间保持安全停车 | [已有地图定位](docs/acceptance.md#已有地图定位) |
| Frontier 自主探索（随机安全起点） | `structured_loop_3d`、`slam_world`、`large_warehouse` 三世界各 `5/5 ACCEPTED`；Nav2 故障注入准确归类为 `INFRA_UNSTABLE` | [自主探索验收](docs/acceptance.md#frontier-exploration) |
| RGB-D 视觉建图 + 3D LiDAR 避障 | 在线两圈接受 `134` 次视觉回环，位置 RMSE `0.093 m`、末端误差 `0.031 m`、处理 P95 `64.7 ms`；通过近距离突发障碍回归 | [RGB-D 验收](docs/acceptance.md#rtab-map-rgb-d-在线基线) |
| 动态障碍与完全封路安全验收 | 3D 动态障碍绕行净空 `0.321 m`、零碰撞；2D/3D 完全封路均稳定判定 `NO_VALID_PATH` 并在 ~30 s 内停稳 | [导航安全验收](docs/acceptance.md#动态障碍与完全封路) |

## 安装

环境要求：**Ubuntu 24.04**、**ROS 2 Jazzy** 和 **Gazebo Harmonic（Gazebo Sim 8）**，也支持安装了对应图形驱动的 **WSL2**。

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

运行 RTAB-Map 或 MOLA 示例前，请先安装对应的 ROS 2 二进制包（如 `ros-jazzy-rtabmap-ros`、`ros-jazzy-mola-lidar-odometry` 等）。完整依赖列表、WSL2 配置（含 RTAB-Map 时钟修复）及首次仿真检查见[安装与首次运行](docs/getting-started.md)。

## 快速开始

> [!IMPORTANT]
> 下面的完整仿真入口**每次只运行一条**。切换示例前，请先在原终端按一次 `Ctrl+C`，等所有进程完全退出后再启动下一个。

```bash
# 1. 2D 激光建图（另开一个终端用键盘驾驶小车）
ros2 launch slam_robot_bringup mapping_simulation.launch.py

# 2. RTAB-Map 3D 激光在线建图
ros2 launch slam_robot_slam_3d rtabmap_3d_simulation.launch.py

# 3. RTAB-Map RGB-D 视觉建图（轮速 + IMU 提供里程计）
ros2 launch slam_robot_slam_3d rtabmap_rgbd_simulation.launch.py

# 4. RTAB-Map RGB-D 建图 + 3D LiDAR 避障（可在 RViz 直接点击导航目标）
ros2 launch slam_robot_slam_3d rtabmap_rgbd_navigation_simulation.launch.py

# 5. 自研 3D 激光自主探索并保存快照（请选用未占用的文件名以免覆盖旧图）
ros2 launch slam_robot_slam_3d custom_3d_exploration_simulation.launch.py \
  snapshot_path:="$HOME/.ros/slam_world-v5.snapshot"
```

- 第一次运行建图？请先参考[键盘驾驶](docs/2d-workflows.md#键盘驾驶)。
- 运行自主探索后，请等终端提示快照保存成功再退出；下次可直接[加载快照进入只读导航或续建](docs/3d-workflows.md#自研快照保存与恢复)，无需重新建图。

## 支持的工作流

| 目标场景 | 推荐链路与入口文档 |
| --- | --- |
| 2D 激光建图与导航 | 使用 SLAM Toolbox 或自研 2D SLAM 建图，保存为 YAML/PGM 后交给 AMCL 定位与 Nav2 导航。[2D 工作流](docs/2d-workflows.md) |
| 3D 激光在线建图与导航 | 使用 RTAB-Map 或自研 3D SLAM；Nav2 在二维投影地图上规划，用实时 3D 点云避障。[3D 工作流](docs/3d-workflows.md) |
| 在已有地图上重定位 | 2D 使用 [AMCL](docs/2d-workflows.md#amcl-与-nav2-导航)；自研 3D 支持末端恢复、RViz 手动指定或[全局自动重定位](docs/3d-workflows.md#快照重定位)。 |
| 自主探索未知环境 | [Frontier Exploration](docs/3d-workflows.md#自主-frontier-exploration) 在已知与未知区域边界选择目标，支持固定起点或安全随机起点。 |
| 视觉建图 + 激光避障 | RTAB-Map 消费 RGB-D 与里程计负责建图/定位；3D LiDAR 仅服务于 Nav2 障碍层与碰撞监视器。[启动步骤](docs/3d-workflows.md#rtab-map--nav2-在线导航) |

**关键系统约束**：
- 默认启用轮速 + IMU 二维 EKF 里程计（`odometry_mode:=wheel_imu`），2D 与 3D 激光雷达在同一机器人模型上互斥。
- 同一时刻只能有一个节点发布 `map -> odom` 变换。
- 仿真真值 `/ground_truth/odom` 仅用于自动化测试与误差评分，严禁进入 SLAM、EKF 或导航估计链路。
- 更多数据流、TF 树与范围边界见[系统架构](docs/architecture.md)与[项目状态](docs/status.md)。

## 仓库结构

| 路径 | 职责 |
| --- | --- |
| [`src/slam_robot_description`](src/slam_robot_description/README.md) | 差速机器人 Xacro/URDF 模型、传感器参数与可视化配置 |
| [`src/slam_robot_gazebo`](src/slam_robot_gazebo/README.md) | Gazebo Sim 测试世界、ROS–Gazebo 桥接、协方差适配与安全随机出生采样 |
| [`src/slam_robot_bringup`](src/slam_robot_bringup/README.md) | 2D 建图、定位、导航、自研 SLAM 与回归的顶层组合启动入口 |
| [`src/slam_robot_slam`](src/slam_robot_slam/README.md) | SLAM Toolbox 配置、自研 C++17 2D SLAM、数据录制与算法测试 |
| [`src/slam_robot_slam_3d`](src/slam_robot_slam_3d/README.md) | 自研 C++17 3D SLAM、v5 快照与重定位、RTAB-Map / MOLA 集成及回归 |
| [`src/slam_robot_navigation`](src/slam_robot_navigation/README.md) | AMCL、Nav2、在线 SLAM 导航、重定位暂停/恢复与 Frontier Exploration |
| [`docs/`](docs/README.md) | 操作指南、架构设计、性能标定、验收记录与故障排查 |
| `tools/` | 重定位/双胞胎房间回归脚本、导航恢复测试与 WSL2 RTAB-Map 时钟补丁 |

## 测试与验证

先运行包内单元测试、pytest 与静态检查：

```bash
colcon test && colcon test-result --all
```

除包内测试外，项目通过四类系统级手段保证回归质量：
- **固定数据集离线回放**：在相同传感器流上对比各算法的轨迹精度、回环与地图质量，见[固定数据集](docs/datasets.md)。
- **多轮活动仿真 campaign**：在不同起点重复运行自主探索，区分算法失败与环境异常，有效次数不足时整批不下结论。
- **故障注入测试**：模拟 Nav2 启动失败或运行中退出，确认探索器上报异常而非误报地图完成。
- **地图与快照持久性校验**：重新加载保存的地图/快照，核对文件内容与重定位行为，确保只读导航不会改写快照。

完整门限、结论与方法论见[验收记录](docs/acceptance.md)与[验证方法](docs/methodology.md)。

## 文档

完整目录请查看[文档索引](docs/README.md)，常用入口如下：

- [安装与首次运行](docs/getting-started.md) — 依赖安装、构建、WSL2 设置与首次检查
- [2D 工作流](docs/2d-workflows.md) | [3D 工作流](docs/3d-workflows.md) — 建图、定位、导航与自主探索详细命令
- [系统架构](docs/architecture.md) | [项目状态](docs/status.md) | [项目路线图](plan.md) — 接口设计、已完成阶段与范围边界
- [常见问题](docs/troubleshooting.md) | [故障归因与工程事件](docs/incidents.md) — 常见排障与关键根因记录

> [!TIP]
> 在 WSL2 上如果遇到 RTAB-Map 停止更新 TF，请参见[WSL2 下 RTAB-Map 的 TF 时钟修复](docs/getting-started.md#wsl2-下-rtab-map-的-tf-时钟修复)。
> RGB-D 导航中近距离突发障碍的处理与复测记录见[结构化走廊测试](docs/acceptance.md#结构化走廊障碍注入时机-ab)。

## 后续可选改进

- [ ] 在[对称房间测试](docs/acceptance.md#两个房间看起来一样怎么办)的基础上，继续验证建图后环境变化及多层相似布局场景；自研 3D 当前仅在同一平面内搜索位姿，必要时需[手动指定初始位置](docs/3d-workflows.md#快照重定位)。
- [ ] 为自研 2D SLAM 增加关键帧、约束和位姿图序列化以支持续建；当前仅导出供 AMCL/Nav2 使用的 YAML/PGM，见[自研 2D 地图保存](docs/2d-workflows.md#保存自研地图并交给-nav2)。
- [ ] 让 Nav2 持久化已发现的封路信息；当前封口移出激光视野后，规划器可能再次选择该路径，见[封路测试](docs/incidents.md#代价地图会忘记看不见的封路)。
- [ ] 排查 Gazebo 偶尔在测试结束、快照保存后退出时报段错误的原因，见[已知问题](docs/incidents.md#已知外部边界)。
- [ ] 支持在多楼层场景中随机选择安全起点；当前仅支持单层平面采样，见[起点选择规则](docs/3d-workflows.md#自主-frontier-exploration)。

## 许可证

本项目采用 [GNU General Public License v3.0 (GPL-3.0)](LICENSE) 开源许可证。
