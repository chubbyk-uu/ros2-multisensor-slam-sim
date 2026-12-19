# slam_robot_gazebo

本包提供 Gazebo Sim 世界、差速驱动系统和 ROS-Gazebo 桥接配置。

启动：

```bash
ros2 launch slam_robot_gazebo simulation.launch.py
```

无界面启动：

```bash
ros2 launch slam_robot_gazebo simulation.launch.py gui:=false
```

当前已桥接 `/clock`、`/cmd_vel`、里程计、`/ground_truth/odom`、
`/joint_states`、LiDAR、`/imu/data_raw` 和所需 TF。
默认加载 `worlds/slam_world.sdf`，其中包含外围墙、非对称隔墙、箱体、圆柱路标和回环通道。
2D LiDAR 通过 `/scan` 发布 720 点、10 Hz 的 360° `sensor_msgs/LaserScan`，坐标系为 `lidar_link`。

3D LiDAR 通过独立入口启动：

```bash
ros2 launch slam_robot_gazebo lidar_3d_simulation.launch.py
```

它发布 10 Hz、720 × 16 的 `/lidar_3d/points`，坐标系为
`lidar_3d_link`。`sensor_variant:=2d|3d` 保证两套雷达互斥，因而 3D
配置没有 `/scan`，默认 2D 配置也不承担 3D 点云开销。两种配置均发布
100 Hz `/imu/data_raw`，噪声、启动偏置及频率可通过 launch 参数调整。

RGB-D 模型与数据接口可通过独立入口检查：

```bash
ros2 launch slam_robot_gazebo rgbd_simulation.launch.py
```

该入口默认组合 3D LiDAR、轮速 + IMU 和前向 RGB-D 相机，发布：

- `/camera/color/image_raw` 与 `/camera/color/camera_info`；
- `/camera/depth/image_raw` 与 `/camera/depth/camera_info`；
- 可选 `/camera/depth/points`。

RGB 与深度默认均为 `640 × 480 @ 30 Hz`，水平视场 `70°`，有效深度范围
`0.20–6.00 m`，消息统一使用 `camera_optical_frame`。稠密点云会明显增加
Gazebo–ROS 数据复制和 RViz 负载，因此默认不桥接；需要检查空间对齐时使用：

```bash
ros2 launch slam_robot_gazebo rgbd_simulation.launch.py \
  rgbd_pointcloud:=true
```

随后在 RViz 中启用 `RGB-D Point Cloud` 显示。相机分辨率、频率、视场和深度
裁剪均为 launch 参数；正式默认仍是 `640 × 480 @ 30 Hz`，高分辨率只用于
受控对照，不作为当前性能契约。

无界面的数据契约回归为：

```bash
ros2 launch slam_robot_gazebo rgbd_sensor_regression.launch.py
```

它检查图像尺寸和编码、CameraInfo、仿真时间频率、RGB/Depth 同步、有限深度
范围以及 `base_link -> camera_optical_frame`。若显式检查点云，当前机器应使用
调试门限运行：

```bash
ros2 launch slam_robot_gazebo rgbd_sensor_regression.launch.py \
  require_pointcloud:=true minimum_rate:=18.0 \
  minimum_paired_fraction:=0.75 maximum_p95_gap:=0.20
```

点云档只证明接口与空间对齐，不代表图像仍满足默认 30 Hz 性能契约。

RGB8、32FC1 Depth 和组织化彩色点云的单帧大小都超过 Fast DDS 默认约
`512 KiB` 的共享内存段。沿用 climbot 大图传输的已验证经验，本包只给
`rgbd_image_bridge` 和可选的 `rgbd_pointcloud_bridge` 注入
`config/fastdds_rgbd.xml`：共享内存段为 `64 MiB`，同时保留 UDPv4。图像和点云
没有并回承载 `/clock`、里程计、IMU 与控制消息的通用 bridge，避免大消息转换或
流控拖住小消息。若操作者已经设置 `FASTRTPS_DEFAULT_PROFILES_FILE`，该配置优先；
也可通过 `rgbd_dds_profiles_file:=...` 显式指定。

默认 `odometry_mode:=wheel_imu` 将 Gazebo 的裸轮速消息桥接为
`/wheel/odom_raw`，再由轻量适配节点补充有限、非零且可调
的协方差，发布 `/wheel/odom` 和 `/imu/data`。`robot_localization` 只融合
轮速平移和 IMU 偏航角速度，唯一发布 `/odom` 与该 TF。显式设置
`odometry_mode:=wheel` 时由 Gazebo 唯一发布 `/odom` 和
`odom -> base_footprint`，作为纯轮式对照。两种模式使用不同 bridge YAML，
但始终只启动一个 `ros_gz_bridge` 进程。

适配参数位于 `config/sensor_covariance.yaml`。其中轮速横向速度标准差
`0.005 m/s` 小于纵向的 `0.02 m/s`，用有限协方差表达差速底盘的非完整
约束；IMU 角速度和线加速度标准差分别为 `0.0021 rad/s` 与
`0.0207 m/s²`，绝对姿态明确标记为未知。不能只修改 bridge 消息类型：
Gazebo DiffDrive 实际发布的是不带协方差的 `gz.msgs.Odometry`。

可自动比较正常附着和单侧低摩擦条件下的轮速、融合里程计与自研 2D
SLAM：

```bash
ros2 launch slam_robot_bringup imu_fusion_regression.launch.py \
  odometry_mode:=wheel_imu profile:=normal
ros2 launch slam_robot_bringup imu_fusion_regression.launch.py \
  odometry_mode:=wheel_imu profile:=slip \
  left_wheel_friction:=0.15 right_wheel_friction:=1.2
```

回归会检查协方差有效性、直行和平转误差；正常路面要求融合航向不明显
劣化，打滑场景则要求它相对轮速航向至少改善 `2°`。任一条件不满足都会
返回非零退出码。

`worlds/degenerate_corridor.sdf` 是自研 SLAM 的受控退化场景：33 m 长、
2.6 m 净宽的平行墙走廊，中段在 LiDAR 量程内没有纵向几何特征，入口和
出口各保留一个避开中心线的非对称锚点。可通过 bringup 包的
`corridor_slam_regression.launch.py` 启动。

`worlds/repeated_rooms.sdf` 包含两间相距 8 m、主要墙体和四个大型路标
完全重复的房间，并在每间房各保留一个微弱的独有特征。中心通道供自动
往返路线使用；该场景通过 `repeated_structure_slam_regression.launch.py`
验证相似地点不会触发假回环，同时真正返回后仍能建立闭环。

`worlds/large_warehouse.sdf` 是约 `26 × 20 m` 的非对称仓储场景，外围
留有 3 m 宽的矩形回归路线，内部布置错列货架、立柱和独特锚点。通过
`large_scale_slam_regression.launch.py` 可执行两圈约 155 m 的长时间
回归，验证关键帧、Path、回环重建和资源占用随运行时间增长时的稳定性。

`worlds/structured_loop_3d.sdf` 是给 3D LiDAR SLAM 用的 `27 × 15 m` 环形
走廊：机器人从原点朝 `+x` 出发，沿南 24 m、东 12 m、北 24 m、西 12 m
走完 72 m 回到起点，全程净宽 `2.8 m`，最窄处仍有 `1.94 m`。

与其余几个世界不同，它的立体结构是按传感器几何布置的，而不是把墙加高。
16 线、垂直 `±15°`、装在 `0.18 m` 的雷达，面对 `1.4 m` 外的侧墙只能采到
`0.75 m` 一条窄带，因此高墙对侧向观测没有任何贡献。真正填满垂直视场的是
沿视线方向、`5–15 m` 处的结构：东侧两道净空 `2.08 m` 的过顶桁架、北侧
`0.6 / 1.4 / 2.3 m` 三级阶梯货架和一块雨棚、西侧一组高度各异的柱体。
南侧 24 m 刻意只在两端各放一个矮标志，中段 21 m 没有纵向几何。

世界还包含两个高度感知导航靶标。东侧第一道门洞下沿为 `0.55 m`，高于
含 3D 雷达的 `0.35 m` 机器人和 `0.45 m` 安全扫掠上限，必须允许通过；
北侧柱体的底座半径仅 `0.07 m`，但 `z=0.18–0.44 m` 的柱帽半径为
`0.40 m`，导航必须按柱帽最大外轮廓绕行，而不能贴着细底座通过。

需要注意南段是**弱观测**而不是完全退化：`20 m` 量程的 3D 雷达从中段仍能
打到 `27 m` 外壳的两端墙面，要做到真正秩亏需要超过 40 m 的直段，应另建
专用世界。

可用现有 3D 启动入口指定该世界运行：

```bash
ros2 launch slam_robot_slam_3d rtabmap_3d_simulation.launch.py \
  world:=$(ros2 pkg prefix slam_robot_gazebo)/share/slam_robot_gazebo/worlds/structured_loop_3d.sdf
```

`/ground_truth/odom` 由 Gazebo OdometryPublisher 根据世界位姿生成，父坐标系为 `world`，子坐标系为 `base_footprint`。它只用于算法误差评估，不能作为 SLAM 或导航输入。

默认会打开 RViz；仅运行 Gazebo 时可传入 `rviz:=false`。

Gazebo 是仿真栈的生命周期根节点：GUI 被关闭、服务器异常退出或无界面服务器结束时，
`simulation.launch.py` 会触发整套 launch 关闭，避免 `/clock` 停止后留下仍在运行的
SLAM、Nav2、RViz 或探索节点。正常结束完整入口应回到原 launch 终端按一次
`Ctrl+C`；关闭 Gazebo 窗口等价于终止本轮仿真。

在 WSL2 中 launch 默认启用 Mesa D3D12 并选择 NVIDIA 显卡，避免回退到 CPU 软件渲染。可使用 `wsl_gpu_adapter:=AMD` 或 `wsl_gpu_adapter:=Intel` 选择其他适配器，也可使用 `use_wsl_gpu:=false` 禁用该设置。

`safe_spawn_sampler` 从受支持 SDF 的 collision 采样。非静态模型按初始位姿
额外避让 0.25 m；严格模式可用 `--reject-non-static`。

```bash
ros2 run slam_robot_gazebo safe_spawn_sampler \
  --world /absolute/path/to/world.sdf --count 5 --seed 42
```

默认安全体积为平面外接半径 `0.336 m` 加 `0.15 m` 余量，以及从参考地面到
`0.48 m` 的垂直扫掠体；后者包含 3D 机器人 `0.35 m` 高度、`0.10 m` 顶部余量
和 Gazebo `0.03 m` 生成抬升。采样只发生在参考原点所在的连通支撑面，输出 JSON；
`--debug-pgm` 可输出安全栅格和样本位置。

当前性能配置：

- 物理循环为 250 Hz，仿真实时率目标为 1.0。
- Gazebo 阴影和激光射线可视化关闭；`/scan` 数据不受影响。
- RViz 刷新率为 20 Hz，TF 显示默认关闭。
- 当前 Jazzy 随附的 JointStatePublisher 可能忽略 `<update_rate>`，因此 `/joint_states` 会跟随物理循环发布；这不影响 SLAM。
