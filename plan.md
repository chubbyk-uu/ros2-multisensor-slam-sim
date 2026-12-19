# 项目路线图

这里说明项目的目标、已完成的工作和后续范围。具体测试结果见[项目状态](docs/status.md)，
早期任务和整改记录见[计划历史档案](docs/archive/project-plan-history.md)。

## 项目目标

项目使用 ROS 2 Jazzy 和 Gazebo Sim 模拟一台差速小车。先验证机器人模型、
传感器、时间戳和坐标系，再用成熟算法跑通测试，最后在相同条件下验证自研算法。主要目标是：

1. 2D LiDAR 建图、定位与导航；
2. 自研 2D 激光 SLAM；
3. 3D LiDAR 成熟基线与自研 3D SLAM；
4. 在线导航和 Frontier Exploration；
5. 完成 RTAB-Map RGB-D 建图/定位与 3D LiDAR Nav2 障碍感知的松耦合导航链路，
   并保留自研 3D LiDAR SLAM 作为独立算法链路。

## 已完成阶段

- 2D 官方链路：SLAM Toolbox、地图保存、AMCL、Nav2 与自动回归。
- 自研 2D SLAM：相关匹配、退化处理、关键帧、后台回环、Ceres 位姿图和地图重建。
- 轮速 + IMU：协方差适配、`robot_localization` 二维 EKF、正常/打滑回归。
- 3D 成熟基线：RTAB-Map、MOLA、二维导航投影和高度语义障碍验收。
- 自研 3D SLAM：GICP 局部前端、Scan Context + GICP 回环、后台 SE(2) 位姿图、
  全局点云、二维投影、快照恢复和只读 localization。
- Frontier Exploration：在线建图、Nav2 调度、自动快照、安全随机出生、三世界
  独立验证，以及 Nav2 依赖故障的可分类退出。
- RGB-D 导航：RTAB-Map 使用 RGB-D 和轮速 + IMU 里程计完成建图/定位，Nav2 使用
  深度投影地图规划，独立 3D LiDAR 为代价地图和碰撞监视器提供障碍数据。

## 当前工程约束

- 所有仿真节点使用 `use_sim_time`；完整 TF 与包职责以
  [系统架构](docs/architecture.md) 为准。
- `/ground_truth/odom` 只用于评分和测试控制，禁止进入 SLAM、EKF 或导航估计。
- 2D 与 3D LiDAR 模型互斥；同一时间只有一个节点发布 `map -> odom`。
- 大场景、固定包和活动 campaign 的结论必须区分：固定输入验证算法行为，
  活动仿真验证导航与物理交互。

## 当前维护范围

使用已有地图时，2D 由 AMCL 定位。自研 3D 可以从上次位置恢复，也可以手动指定
起点或让小车自动搜索。自研 3D 只读导航时，如果定位中断，小车会停车。
在等待期限内找回位置后，Nav2 会重新规划到原目标的路线。见[验收与复现](docs/acceptance.md#导航途中搬移机器人)。

重定位的六个实施步骤、3D 算法对比和 RGB-D 测试已整理到[阶段归档](docs/archive/2026-12-19-milestones.md)。
后续可以改进的地方列在 [README 末尾](README.md#后续可选改进)。

### 当前明确不做

- 不实现视觉回环候选辅助、视觉几何约束或 LiDAR—视觉联合位姿图。
- 不把 RGB-D 深度作为 3D LiDAR 障碍层的补充来源；导航安全链以 3D LiDAR 为准。
- 不增加双目相机，不融合 2D 与 3D LiDAR，也不把缺少逐点时间的仿真链路称为 LIO。
- 后续扩展限于已有传感器的定位与重定位，不再新增传感器主线。

## 开发与验证策略

每次只引入一个可验证功能：先检查节点、话题、时间戳、TF 与 RViz 空间对齐，再调
算法参数；正式结论必须记录输入、命令、门限、结果与已知边界。详细的 A/B、固定包、
活动 campaign 与故障注入方法见[验证方法](docs/methodology.md)。
