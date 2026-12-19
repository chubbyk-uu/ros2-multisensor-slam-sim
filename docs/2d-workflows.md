# 2D 建图、导航与自研 SLAM

本文汇总 2D LiDAR 的日常操作。环境安装和构建见
[安装与首次运行](getting-started.md)，TF 与节点职责见
[系统架构](architecture.md)。

## 键盘驾驶

仿真启动后，在另一个已加载工作区的终端运行：

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard \
  --ros-args -r cmd_vel:=/cmd_vel
```

使用 Nav2 前应退出键盘遥控，避免两个节点同时向 `/cmd_vel` 发布速度。

## SLAM Toolbox 建图

一条命令启动 Gazebo、默认轮速 + IMU EKF、SLAM Toolbox 和建图 RViz：

```bash
ros2 launch slam_robot_bringup mapping_simulation.launch.py
```

需要纯轮式里程计对照时：

```bash
ros2 launch slam_robot_bringup mapping_simulation.launch.py \
  odometry_mode:=wheel
```

建议先直行检查扫描与墙体对齐，再低速转弯，最后绕场景形成闭环。运行中可
检查：

```bash
ros2 lifecycle get /slam_toolbox
ros2 topic hz /map
ros2 run tf2_ros tf2_echo map odom
```

### 自动保存地图

建图完成后，在 launch 终端按一次 `Ctrl+C`。关机钩子会先保存再退出，请等待
出现 `Save completed`，不要连续按多次 `Ctrl+C`。保存阶段会同步等待服务和
磁盘写入，异常时最多约 45 秒后放弃保存并继续关闭 SLAM 进程。

默认生成：

- `maps/slam_map.yaml`、`maps/slam_map.pgm`：Map Server 和 AMCL 使用。
- `maps/slam_map.posegraph`、`maps/slam_map.data`：恢复 SLAM Toolbox 位姿图。

`maps/` 根目录下的地图都是每次运行的产物，不进入版本控制，因此自动保存
不会弄脏工作区。随仓库分发的演示地图单独放在 `maps/reference/`，说明见
[地图目录](../maps/README.md)。

指定输出前缀：

```bash
ros2 launch slam_robot_bringup mapping_simulation.launch.py \
  map_output_prefix:="${SLAM_WS}/maps/room_01"
```

运行中手动保存检查点：

```bash
ros2 run slam_robot_slam save_slam_map \
  "${SLAM_WS}/maps/checkpoint"
```

临时关闭退出自动保存：

```bash
ros2 launch slam_robot_bringup mapping_simulation.launch.py \
  auto_save_map:=false
```

## AMCL 与 Nav2 导航

确认 `maps/slam_map.yaml` 和 `maps/slam_map.pgm` 存在，然后启动：

```bash
ros2 launch slam_robot_bringup navigation_simulation.launch.py
```

还没建过图？可以直接使用仓库里的演示地图：

```bash
ros2 launch slam_robot_bringup navigation_simulation.launch.py \
  map:="${SLAM_WS}/maps/reference/slam_map.yaml"
```

机器人默认从地图原点出发。等 RViz 中的激光点和墙体对齐后，点击 **Nav2 Goal**，
在目标位置按下鼠标，沿希望小车到达时面朝的方向拖动。

**小车不在地图原点，但你知道它在哪。** 在 RViz 中点击 **2D Pose Estimate**，
在地图上标出小车的当前位置和朝向。也可以在启动时告诉 AMCL：

```bash
ros2 launch slam_robot_bringup navigation_simulation.launch.py \
  initial_pose_x:=1.0 initial_pose_y:=-0.5 initial_pose_yaw:=1.57
```

这里的 `initial_pose_*` 只告诉 AMCL 从哪里开始定位，不会移动 Gazebo 里的小车。
要改变小车在仿真中的起点，用 `spawn_x`、`spawn_y` 和 `spawn_yaw`。

**不知道小车在哪。** 可以让 AMCL 在整张地图上搜索。下面的例子只把起点告诉
Gazebo，不告诉 AMCL。请在仓库根目录运行，每个终端都要先加载工作区环境。

```bash
ros2 launch slam_robot_bringup navigation_simulation.launch.py \
  map:="$PWD/maps/reference/slam_map.yaml" set_initial_pose:=false \
  spawn_x:=2.925 spawn_y:=-1.125 spawn_yaw:=0.24
```

等地图出现在 RViz 中且 AMCL 激活后，在第二个终端运行：

```bash
ros2 service call /reinitialize_global_localization std_srvs/srv/Empty '{}'
```

服务返回成功只表示 AMCL 已把候选位置（粒子）分散到整张地图上。
确认小车周围有足够空间后，用[键盘遥控](#键盘驾驶)让它原地缓慢旋转。
等粒子聚集到一处、激光点与墙体重合后，**先退出键盘遥控，再发送导航目标**。

为什么要旋转？从不同朝向观察周围的墙和障碍物，有助于排除看起来相似的位置。
`set_initial_pose:=false` 时，AMCL 默认最多使用 15,000 个粒子
（`global_particles`），用 `beam` 模型比较 60 束激光的实测距离和地图预测距离。
已知起点时仍用原来的配置。测试结果见[已有地图定位](acceptance.md#已有地图定位)。

无界面运行：

```bash
ros2 launch slam_robot_bringup navigation_simulation.launch.py \
  gui:=false use_rviz:=false
```

导航回归与动态障碍物测试：

```bash
ros2 run slam_robot_navigation navigation_regression.py
ros2 run slam_robot_navigation navigation_regression.py \
  --scenario dynamic-obstacle
```

测试检查目标结果、恢复次数、AMCL 终点误差和代价地图标记。动态场景结束后
会自动移除测试箱体。完整参数见
[导航包说明](../src/slam_robot_navigation/README.md)。

完全封路验收在专门的 `blocked_road_world` 中进行，一条命令带起世界、地图和回归：

```bash
ros2 launch slam_robot_navigation blocked_road_regression.launch.py
```

正常场景要求终端打印 `VERDICT PASS` 且命令返回 0；评分进程异常或任一判据失败都会让
launch 返回非零，不再出现“子进程失败但 ros2 launch 成功”的假绿。墙钟看门狗即使在
`/clock` 停止时也会退出，并把 Nav2/Gazebo 依赖失活打印为 `INFRA_UNSTABLE`。

判据的负向对照可直接执行，不需要临时编辑世界或脚本：

```bash
ros2 launch slam_robot_navigation blocked_road_regression.launch.py \
  seal_offset_x:=1.5
```

它把封口移出门洞，预期打印 `VERDICT FAIL` 并返回非零；若仍然 PASS，说明验收判据没有
真正区分封路行为。

世界、`<world name>` 和地图必须彼此一致——Gazebo 的实体服务按世界名分命名空间，
地图必须是由这个世界生成的那一张，其中世界名写错会静默失效（spawn 桥接指向不存在的
服务）。因此三者在该 launch 里一起设定，调用方没有写错的机会。

地图不是开车建出来的，而是由世界直接栅格化：

```bash
ros2 run slam_robot_gazebo world_to_occupancy_map \
  src/slam_robot_gazebo/worlds/blocked_road_world.sdf \
  maps/reference/blocked_road_map
```

建图跑一趟会让验收依赖那一趟开得好不好，世界一改还得重来；从世界读则让地图成为几何
的函数。只有机器人真正能到达的空间被标为 free，其余保持 unknown——一张声称了解未访问
空间的地图会让规划器穿过它从没见过的墙。

判据、门限来源与三个失败设计的原因见[验证方法](methodology.md#封路与动态障碍的判据)
与[工程事件](incidents.md#代价地图会忘记看不见的封路)。

## 自研 C++ 2D SLAM

启动 Gazebo、自研前后端和专用 RViz：

```bash
ros2 launch slam_robot_bringup custom_slam_development.launch.py
```

该入口不启动 SLAM Toolbox。主要输出为：

| 名称 | 说明 |
| --- | --- |
| `/custom_slam/map` | 自研 log-odds 占据栅格 |
| `/custom_slam/laser_odom` | 激光匹配位姿与各向异性协方差 |
| `/custom_slam/laser_path` | 限频、限长的匹配轨迹 |
| `/custom_slam/aligned_scan_points` | 局部子图匹配后的扫描 |
| `/custom_slam/pose_graph_path` | 优化后的关键帧路径 |

RViz 中红色为原始扫描，绿色为预处理点，青色为匹配后的扫描，黄色为匹配
轨迹，紫色为位姿图路径。真值只用于回归评分，不进入算法。

### 保存自研地图并交给 Nav2

自研入口默认在收到一次 `Ctrl+C` 后，将 `/custom_slam/map` 保存为：

- `maps/custom_slam_map.yaml`
- `maps/custom_slam_map.pgm`

等待终端显示 `[custom_auto_save_map] Save completed` 后再启动导航。自研 SLAM
目前不序列化位姿图，因此不会生成 SLAM Toolbox 使用的 `.posegraph` 和
`.data`。保存器异常时最多等待 30 秒，随后仍会关闭自研 SLAM 节点，避免留下
继续发布 `/custom_slam/map` 的孤儿进程。指定其他输出前缀：

```bash
ros2 launch slam_robot_bringup custom_slam_development.launch.py \
  map_output_prefix:="${SLAM_WS}/maps/custom_room_01"
```

关闭自动保存：

```bash
ros2 launch slam_robot_bringup custom_slam_development.launch.py \
  auto_save_map:=false
```

使用保存的自研地图启动 AMCL 与 Nav2：

```bash
ros2 launch slam_robot_bringup navigation_simulation.launch.py \
  map:="${SLAM_WS}/maps/custom_slam_map.yaml"
```

自研 SLAM 的演示地图同样随仓库分发，位于
`maps/reference/custom_slam_map.yaml`。

导航前必须先关闭自研 SLAM，避免它和 AMCL 同时发布 `map -> odom`。

当前实现包括轮式预测、相关扫描匹配、法向几何退化检测、关键帧局部子图、
后台回环匹配、各向异性位姿图约束、Ceres 优化和优化后射线重放。算法结构、
参数、话题与已知边界见
[自研 SLAM 包说明](../src/slam_robot_slam/README.md)。

## 自研 SLAM 回归入口

| 场景 | 仿真启动 | 判定器 |
| --- | --- | --- |
| 基础路线 | `custom_slam_development.launch.py` | `scan_matcher_benchmark` |
| 退化长走廊 | `corridor_slam_regression.launch.py` | `corridor_regression` |
| 重复结构 | `repeated_structure_slam_regression.launch.py` | `repeated_structure_regression` |
| 快速旋转 | `custom_slam_development.launch.py` | `rotation_regression` |
| 155 m 大场景 | `large_scale_slam_regression.launch.py` | `large_scale_regression` |

典型双终端回归：

```bash
# 终端 1
ros2 launch slam_robot_bringup large_scale_slam_regression.launch.py

# 终端 2
ros2 run slam_robot_slam large_scale_regression
```

固定数据集录制、SHA-256 和 2× 离线回放见
[固定 SLAM 数据集](datasets.md)。性能、精度和标定结果见
[性能与标定](performance.md)，工程审查整改见
[审查整改记录](archive/2026-07-30-review-remediation.md)。

## 普通 rosbag 录制与回放

录制调试数据：

```bash
ros2 launch slam_robot_slam record_slam_data.launch.py
```

默认写入 `bags/slam_data_YYYYMMDD_HHMMSS/`。指定目录：

```bash
ros2 launch slam_robot_slam record_slam_data.launch.py \
  output:="${SLAM_WS}/bags/first_run"
```

不启动 Gazebo，直接回放并运行预处理节点：

```bash
ros2 launch slam_robot_slam play_slam_data.launch.py \
  bag:="${SLAM_WS}/bags/first_run"
```

`/ground_truth/odom` 可以被录制用于离线评估，但禁止作为 SLAM 输入。
