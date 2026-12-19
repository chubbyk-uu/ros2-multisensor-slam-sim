# slam_robot_bringup

本包提供机器人仿真、SLAM 和导航的统一启动入口。

启动完整 2D 建图系统：

```bash
ros2 launch slam_robot_bringup mapping_simulation.launch.py
```

该 launch 会启动 Gazebo、机器人、ROS-Gazebo bridge、默认的轮速 + IMU
二维 EKF、SLAM Toolbox 和建图 RViz。EKF 唯一发布 `/odom` 和
`odom -> base_footprint`；需要纯轮式对照时显式传入 `odometry_mode:=wheel`。

默认只打开一个使用 `map` 固定坐标系的建图 RViz。无界面运行时传入：

```bash
ros2 launch slam_robot_bringup mapping_simulation.launch.py \
  gui:=false use_rviz:=false
```

使用已保存地图启动 AMCL 和完整 Nav2：

```bash
ros2 launch slam_robot_bringup navigation_simulation.launch.py
```

默认加载启动目录下的 `maps/slam_map.yaml`，在地图原点初始化 AMCL 并打开 Nav2 RViz。
未建图时可指定演示地图 `map:="${SLAM_WS}/maps/reference/slam_map.yaml"`。发目标前请退出键盘遥控。

`spawn_x`、`spawn_y`、`spawn_yaw` 设置 Gazebo 出生位姿；`initial_pose_x`、`initial_pose_y`、
`initial_pose_yaw` 设置 AMCL 地图系初值。未知起点传 `set_initial_pose:=false`，
再按[AMCL 全局初始化步骤](../../docs/2d-workflows.md#amcl-与-nav2-导航)操作。

启动自研 2D SLAM 开发环境：

```bash
ros2 launch slam_robot_bringup custom_slam_development.launch.py
```

当前入口启动 Gazebo、默认的轮速 + IMU 二维 EKF、自研 C++ 激光预处理、
扫描匹配/位姿图节点和专用
RViz，不启动 SLAM Toolbox。它发布 `/custom_slam/map` 和
`map -> odom`，但不占用标准 `/map`；因此不能与 SLAM Toolbox 建图入口
同时运行。按一次 `Ctrl+C` 会先自动保存
`maps/custom_slam_map.yaml/.pgm`；该静态地图可通过
`navigation_simulation.launch.py map:=...` 交给 AMCL 和 Nav2。

无界面启动自研 SLAM 退化长走廊回归环境：

```bash
ros2 launch slam_robot_bringup corridor_slam_regression.launch.py
```

需要人工观察时可增加 `gui:=true use_rviz:=true`。启动完成后，在另一个
终端运行 `ros2 run slam_robot_slam corridor_regression`。
研究模式下可传入 `reject_degenerate_loop_closures:=false`，再用
`corridor_regression --return-trip --expect-anisotropic-loop-closure`
验证 rank 1 回环确实以各向异性平移信息进入位姿图；默认仍保守拒绝。

其余自研 SLAM 专用入口：

| 场景 | 启动命令 | 配套判定器 |
| --- | --- | --- |
| 重复结构 | `repeated_structure_slam_regression.launch.py` | `repeated_structure_regression` |
| 155 m 大场景 | `large_scale_slam_regression.launch.py` | `large_scale_regression` |
| 固定数据集录制 | `large_scale_dataset_recording.launch.py` | `large_scale_regression` |

例如运行大场景回归：

```bash
# 终端 1
ros2 launch slam_robot_bringup large_scale_slam_regression.launch.py

# 终端 2
ros2 run slam_robot_slam large_scale_regression
```

固定数据集录制和 2× 离线回放的完整命令、话题白名单与文件指纹见
[docs/datasets.md](../../docs/datasets.md)。
