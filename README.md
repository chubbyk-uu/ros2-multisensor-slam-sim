# ROS 2 多传感器 SLAM 仿真

在 Gazebo 里，你可以遥控一台差速小车建图，也可以让它自己探索房间。
有了地图，就能在 RViz 里指定目的地，让 Nav2 规划路线并避开障碍物。

项目使用 ROS 2 Jazzy，提供 2D 激光、3D 激光和 RGB-D 三种建图方式。
除了 SLAM Toolbox 和 RTAB-Map，还可以用同一台车测试自研的 2D 和 3D SLAM 算法。

![Gazebo 中的差速机器人和室内 SLAM 测试环境](docs/images/gazebo-simulation.png)

![RViz 中的地图、激光、代价地图和导航状态](docs/images/nav2-navigation.png)

## 安装

环境要求为 Ubuntu 24.04、ROS 2 Jazzy 和 Gazebo Harmonic（Gazebo Sim 8），也支持
装有对应图形驱动的 WSL2。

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

运行 RTAB-Map 或 MOLA 示例前，请先安装对应的包。依赖列表、WSL2 设置和仿真检查步骤见
[安装与首次运行](docs/getting-started.md)。

## 快速开始

下面的命令**每次只运行一条**。切换示例前，先在原终端按一次 `Ctrl+C`，等程序退出。

```bash
# 用 2D 激光建图，另开一个终端用键盘驾驶小车
ros2 launch slam_robot_bringup mapping_simulation.launch.py

# RTAB-Map 3D 在线建图
ros2 launch slam_robot_slam_3d rtabmap_3d_simulation.launch.py

# 用 RGB-D 相机建图，轮速和 IMU 提供里程计数据
ros2 launch slam_robot_slam_3d rtabmap_rgbd_simulation.launch.py

# RTAB-Map RGB-D 建图 + 3D LiDAR 避障，可在 RViz 点击目标
ros2 launch slam_robot_slam_3d rtabmap_rgbd_navigation_simulation.launch.py

# 让小车用 3D 激光自主探索并保存地图。请选一个未使用的文件名，以免覆盖旧图。
ros2 launch slam_robot_slam_3d custom_3d_exploration_simulation.launch.py \
  snapshot_path:="$HOME/.ros/slam_world-v5.snapshot"
```

第一次建图？先看[键盘驾驶](docs/2d-workflows.md#键盘驾驶)。
如果刚跑完上面的自主探索，等终端提示快照保存成功后再退出。
下次可直接[加载这份快照导航](docs/3d-workflows.md#自研快照保存与恢复)，不用重新建图。

## 当前状态

| 想做什么 | 使用哪种方式 |
| --- | --- |
| 用 2D 激光建图和导航 | 用 SLAM Toolbox 或自研 2D SLAM 建图，保存后用 AMCL 定位、Nav2 导航。[2D 操作指南](docs/2d-workflows.md) |
| 用 3D 激光边建图边导航 | 选用 RTAB-Map 或自研 3D SLAM。Nav2 在二维地图上规划，用实时点云避障。[3D 操作指南](docs/3d-workflows.md) |
| 在已有地图上找回位置 | 2D 用 [AMCL](docs/2d-workflows.md#amcl-与-nav2-导航)；自研 3D 可从上次位置恢复、在 RViz 指定位置，或[自动重定位](docs/3d-workflows.md#快照重定位)。 |
| 让机器人自己探索 | [Frontier Exploration](docs/3d-workflows.md#自主-frontier-exploration) 会在已知和未知区域的交界处选择下一个目标。可从固定位置或随机安全位置出发。 |
| 用相机建图、雷达避障 | RTAB-Map 用 RGB-D 图像和里程计建图、定位；Nav2 用 3D 激光避障。激光点云不参与视觉建图。[启动步骤](docs/3d-workflows.md#rtab-map--nav2-在线导航) |

机器人默认融合轮速与 IMU 数据。2D 和 3D 激光雷达每次只装一种。
同一时间只能有一个节点发布 `map -> odom`。仿真真值 `/ground_truth/odom` 只用于
测试和评分，不参与定位、建图或导航。详见[系统架构](docs/architecture.md)和[项目状态](docs/status.md)。

## 如何验证

项目通过自动测试、固定输入回放和活动仿真验证不同链路。先运行包内测试：

```bash
colcon test && colcon test-result --all   # gtest、pytest 与静态检查
```

- **回放同一份传感器数据**，比较不同算法的定位误差、回环和地图质量。录制与回放步骤见[固定数据集](docs/datasets.md)。
- **多次运行 Gazebo 仿真**，观察机器人能否在不同起点完成探索。测试会区分算法失败和运行环境异常；有效次数不足时，整批不下结论。
- **模拟故障**，检查 Nav2 未能启动或中途停止时，探索器能否报告故障，而不是误报探索完成。
- **保存后重新加载地图**，核对文件内容和定位结果，确认只读导航不会改写快照。

结论、门限与结果 JSON 见[验收记录](docs/acceptance.md)，实验设计原则见
[验证方法](docs/methodology.md)。

## 文档

[文档索引](docs/README.md)列出了操作指南、测试结果、排障说明和历史记录。

在 WSL2 上遇到 RTAB-Map 不再更新 TF 时，参见[时钟补丁安装说明](docs/getting-started.md#wsl2-下-rtab-map-的-tf-时钟修复)。
RGB-D 导航遇到近距离突发障碍时的处理和复测结果见[结构化走廊测试](docs/acceptance.md#结构化走廊障碍注入时机-ab)。

## 后续可选改进

- [ ] 在[对称房间测试](docs/acceptance.md#两个房间看起来一样怎么办)的基础上，继续测试
  建图后环境发生变化、多个楼层布局相似等场景。
  自研 3D 当前只在同一平面内搜索位置和朝向，必要时需[手动指定初始位置](docs/3d-workflows.md#快照重定位)。
- [ ] 为自研 2D SLAM 序列化关键帧、约束和位姿图，使其能够恢复后继续建图；当前
  只保存供 AMCL/Nav2 使用的 YAML/PGM，详见[自研 2D 地图保存](docs/2d-workflows.md#保存自研地图并交给-nav2)。
- [ ] 让 Nav2 记住已经发现的封路位置。目前封口离开雷达视野后，规划器可能再次选择这条路。[封路测试](docs/incidents.md#代价地图会忘记看不见的封路)
- [ ] 排查 Gazebo 偶尔在测试结束、快照保存后退出时报段错误的原因。[已知问题](docs/incidents.md#已知外部边界)
- [ ] 支持在多个楼层随机选择起点。目前只能在同一层选择起点。[起点选择规则](docs/3d-workflows.md#自主-frontier-exploration)

## License

本项目采用 [Apache License 2.0](LICENSE)。
