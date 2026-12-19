# 3D 建图、导航与验收

当前保留两条在线 3D SLAM 链路：RTAB-Map 是成熟验收基线，自研链路已完成
GICP 前端、回环后端、全局地图、Nav2 和 Frontier Exploration。已有地图请直接看
[自研快照保存与恢复](#自研快照保存与恢复)或[快照重定位](#快照重定位)。MOLA GICP
作为不伪造逐点时间字段的纯激光里程计对照。各算法使用相同的 3D LiDAR
机器人变体，但不能同时发布 `map -> odom`。

## 固定 3D 数据集

自研算法与 RTAB-Map 的统一输入已经固化为结构化世界两圈 MCAP：

```bash
ros2 launch slam_robot_slam_3d structured_dataset_recording.launch.py \
  output:="${SLAM_WS}/bags/structured_3d_reference"
```

数据包不记录动态 `/tf` 或任何 SLAM 输出。使用前运行：

```bash
ros2 run slam_robot_slam_3d dataset_contract_check \
  "${SLAM_WS}/bags/structured_3d_reference"
```

完整话题契约、哈希和回放方式见[固定数据集](datasets.md)。

## 自研点云预处理

先启动预处理节点，再回放同一固定输入：

```bash
ros2 launch slam_robot_slam_3d custom_3d_preprocessing.launch.py

ros2 launch slam_robot_slam_3d play_3d_slam_data.launch.py \
  bag:="${SLAM_WS}/bags/structured_3d_reference" rate:=10.0
```

节点输出 `/custom_slam_3d/points_filtered`，其 `frame_id` 和时间戳与原始扫描
一致。过滤顺序为非有限值、量程、本体包围盒、`0.05 m` 建图体素；前端再从
同一帧内部生成 `0.10 m` 注册点云，不增加话题同步。参数全部在
`custom_3d_slam.yaml`。该阶段不发布任何 TF。用下面的工具收集多帧诊断并
检查平均处理预算：

```bash
ros2 run slam_robot_slam_3d preprocessing_regression \
  --ros-args -p minimum_samples:=1000
```

默认链路不启用地面或离群点过滤。scan-to-local-map 前端使用内部 `0.10 m` 点云和
轮速 + IMU 运动初值；二维射线投影使用 `0.05 m` 点云。实验性过滤的对照与结论见下一节；
后续若需要通用地面分类，必须先建立不依赖当前水平地面的输入契约与验收场景。

### 预处理固定包对照

默认配置不启用地面或离群点过滤。为避免在缺少对照时改变建图输入，包内只提供四个
可重放实验 profile：`baseline.yaml`、`low_return.yaml`、`statistical_outlier.yaml` 和
`low_return_statistical_outlier.yaml`，位于 `config/preprocessing_experiments/`。前者的
低位回波项是针对本机器人水平地面、`lidar_3d_link` 坐标系的实验代理，不能称作
通用地面分割；后者使用 PCL 统计离群点过滤。

固定包前端 A/B 使用同一个组合回归入口，只替换预处理 override：

```bash
ros2 launch slam_robot_slam_3d custom_3d_loop_regression.launch.py \
  preprocessor_overrides_file:="$(ros2 pkg prefix slam_robot_slam_3d)/share/slam_robot_slam_3d/config/preprocessing_experiments/baseline.yaml"
```

将最后的文件名替换为其余三个 profile 可复现实验。每次必须从干净的 ROS 图串行启动，
并同时运行 `preprocessing_regression` 收集 1000 帧的点数与耗时；不得用 RViz 地图
观感替代前端误差、退化比例和处理预算。2026-09-02 的四组结果拒绝了三种过滤组合，
默认输入保持不变；数值与判定见[性能与标定](performance.md#固定包地面与离群点-ab)。

## 自研 scan-to-local-map 前端

固定包验证分三个终端运行：

```bash
ros2 launch slam_robot_slam_3d custom_3d_front_end.launch.py

ros2 launch slam_robot_slam_3d play_3d_slam_data.launch.py \
  bag:="${SLAM_WS}/bags/structured_3d_reference" rate:=1.0

ros2 run slam_robot_slam_3d front_end_regression
```

前端采用标准 PCL GICP，并以 `/odom` 的帧间增量作为初值；它不是把 EKF 位姿
直接当作激光结果。关键帧按平移/旋转阈值插入，局部子图只保留最近 12 帧并
再次体素化，因此运行时间和内存不会随全局路程无限增长。子图版本不变的
普通扫描复用 GICP 目标点云和目标协方差，只有新增关键帧或重初始化后才重新
计算。诊断包含匹配状态、对应点数、RMSE、原始/实际运动初值修正量、关键帧
数、目标缓存命中和完整回调耗时。最终对应点
还利用 GICP 目标邻域协方差的最小特征向量作为表面法向，构造平面运动的
`x/y/yaw` 点到平面信息矩阵。平移弱特征方向采用双阈值连续处理：严重退化
时完全保留轮速 + IMU 预测，过渡区逐步恢复 GICP 修正，强方向不受影响。
诊断同时给出特征值、弱方向、实际缩放量，以及平移、平面、偏航三个分项
退化标志。激光里程计协方差会沿实际受抑制的平移弱方向连续放大；完全不
可观测时使用各向同性大协方差，偏航退化时单独放大偏航方差。

固定包的正式时序验收使用 `rate:=1.0`。每帧点云必须由时间戳前后的两条
里程计包夹，节点在两者之间插值；后样本尚未到达时用最多 5 帧的 FIFO
暂存，而不是立即使用滞后的最近邻。过期或队列溢出会明确告警。仅在建图模式，
连续 5 次配准失败后按轮速 + IMU 预测位姿重播种局部子图；正常回归要求该计数为零。
只读定位丢失时保留原图，阻断导航速度。`rate:=2.0` 只作压力测试。
建图时逐帧计算 `map -> odom`，不等回环；只读定位时仅跟踪确认后发布。
EKF 唯一发布 `odom -> base_footprint`。自研链路
已输出全局关键帧重放点云 `/custom_slam_3d/map_cloud` 和高度感知的标准
`/map` `OccupancyGrid`；`custom_3d_navigation_simulation.launch.py` 已用这套
输出接入 Nav2，RTAB-Map 成熟基线入口继续独立保留；
`pose_graph.publish_map_to_odom_tf:=false` 可在只评估局部输出时
显式关闭该 TF。

前端为 `local_map`、`map_cloud`、`/map`、`occupancy_probability` 使用
reliable + transient_local。`local_map` 在建图新增关键帧时发布；只读定位
内部直接匹配恢复点云（实测 110,544 点），不插新帧。查看恢复地图用
`/map` 或 `/custom_slam_3d/map_cloud`。大点云可能超过 Fast DDS 默认的 `512 KiB` 共享内存段。
丢掉一个分片后，可靠读端要等满默认 `3 s` 心跳周期才发现缺口，表现是某一次地图更新
卡住几秒而所有小话题照常——看起来像算力问题，其实是传输配置。
`custom_3d_front_end.launch.py` 因此给这两个节点注入
`config/fastdds_large_cloud.xml`（`64 MiB` 段，同时显式保留 UDPv4，因为声明用户
transport 会关掉内建的那套）。已经自己导出 `FASTRTPS_DEFAULT_PROFILES_FILE` 的
操作者保留自己的 profile；`dds_profiles_file:=` 可显式指定。
`test_large_cloud_transport` 静态守住这条：仓库里每一个 durable writer 要么在被
注入 profile 的 launch 之内，要么在清单里附上它为什么装得下默认段的实测依据，
新增一个 writer 在做出这个判断之前不属于任何一类。

`map_cloud` 不参与实时匹配：节点按 `global_map.rebuild_keyframe_interval` 取全局
关键帧快照，在独立的有界定时批次中按优化位姿重放，并以
`global_map.voxel_leaf_size` 体素去重。回环或新关键帧在重建期间到来时只保留最新
请求，当前重建正常完成后再开始，确保前端回调不被地图重建占用。

### 自研与 RTAB-Map 的固定包对照

要在同一份录制数据上比较两条链路，各回放一趟再比对。两趟消费同一份数据，因此
轨迹、探索策略和实时率都不构成变量：

```bash
ros2 launch slam_robot_slam_3d map_projection_comparison.launch.py \
  stack:=custom  map_topic:=/map \
  output:=/tmp/census_custom.json  trajectory_output:=/tmp/traj_custom.json
ros2 launch slam_robot_slam_3d map_projection_comparison.launch.py \
  stack:=rtabmap map_topic:=/rtabmap/map \
  output:=/tmp/census_rtabmap.json trajectory_output:=/tmp/traj_rtabmap.json \
  database_path:=/tmp/rtabmap_comparison.db
ros2 run slam_robot_slam_3d stack_comparison_report \
  /tmp/traj_custom.json /tmp/traj_rtabmap.json \
  --reference-grid /tmp/census_custom.json \
  --candidate-grid /tmp/census_rtabmap.json
```

每趟同时产出两份 JSON。`map_projection_census` 记录二维投影：自由/占据格数与
面积、`free/(free+occupied)`、已知包围盒和 `/map` 发布间隔。未知格数只作记录不作
判据，因为栅格范围随观测边界增长，建图越多的一侧包住的未知格子也越多。
`stack_trajectory_census` 记录另外三维：相对真值的轨迹漂移、回环事件和资源开销。
只看投影时仍可直接用 `map_projection_compare` 比两份普查。

资源采样按 `/proc/<pid>/cmdline` 的可执行文件字段定位进程，不扫描参数文本；自研链路聚合
`point_cloud_preprocessor_node` 与 `scan_to_map_odometry_node`，RTAB-Map 则采样其单一
`rtabmap` 进程。报告若找不到唯一目标或运行中丢失任一进程，会把资源行标为缺失/部分，
不会静默换成另一个旧实例。

完整进程采样的三趟复测、逐次资源数据和限制条件见
[固定包资源复测结果](results/2026-09-03-stack-resource-validation.json)；轨迹与前一批合并后的
六趟观察见[性能与标定](performance.md#完整进程资源复测与六趟轨迹观察)。

三处设计决定了两条链路是否真的可比：

- **各自锚定自身首样本。** map 系与真值原点无关，不锚定得到的是原点偏移而不是
  漂移。两侧用同一种锚定，误差才能互相对读。
- **按真值时间戳查 TF，而不是取最新变换。** 各传感器、里程计与 TF 的发布时间
  不同。此处测试相对漂移；[未知初值定位](acceptance.md#已有地图定位)则禁止首帧对齐。
- **RSS 不是一条链路的全部开销。** RTAB-Map 把地图放在 sqlite 里，这部分从不出现
  在 RSS 中，而自研链路把等价内容留在进程内存。报告因此把数据库大小列在 RSS
  旁边；只比两个 RSS 会把 RTAB-Map 挪到磁盘上的内存算成它的优势。

回环事件不给比值列：自研报告的是已提交的位姿图约束，RTAB-Map 报告的是
proximity 检测，二者计的不是同一种东西。

要单独衡量前端漂移，两侧都要先关掉回环，否则误差比的是回环质量而不是前端。两个
开关都是单行配置改动，不需要改代码：自研把
`loop_closure.scan_context.minimum_travel_distance` 抬到长于整条轨迹，检索候选恒
为空；RTAB-Map 把 `RGBD/ProximityBySpace` 置 `false`——此处的纯 LiDAR 对照不订阅图像，proximity
是它唯一的回环来源，而 `RGBD/NeighborLinkRefining` 保持开启以保留它的前端 ICP。

单趟结果不能作为结论。固定输入不固定异步回环校验与位姿图提交的顺序，因此一次运行
的回环计数和误差都只是一次抽样。重复若干趟后用分布汇总：

```bash
ros2 run slam_robot_slam_3d stack_comparison_distribution \
  --profile custom=/tmp/traj_custom_1.json,/tmp/traj_custom_2.json,/tmp/traj_custom_3.json \
  --profile rtabmap=/tmp/traj_rtabmap_1.json,/tmp/traj_rtabmap_2.json,/tmp/traj_rtabmap_3.json
```

汇总取中位数并在旁边给出实测范围：三到五趟里一次主机抖动就足以把均值推到能凭空
造出或抹掉一个差异，而重复运行的目的正是不让这种事悄悄发生。没有采到轨迹样本的
运行会被排除并显式标注，不会被静默平均掉。两条链路的 RMSE 比值按实测运行的最好与
最坏配对给出区间，而不是一个数字。

该入口需要先按本文开头录制固定包。

## 自研快照保存与恢复

快照保存了地图、关键帧和机器人上次的位置。自研 3D 使用 **v5** 格式，默认文件是
`~/.ros/custom_slam_3d.snapshot`。仓库不附带这个文件。

**已有地图，想直接导航？** 请跳到[快照重定位](#快照重定位)。
直接运行建图或探索命令会新建地图，保存时可能覆盖同名快照。

### 第一次建图

下面以 `slam_world.sdf` 为例。为保留默认快照，示例把地图另存为
`slam_world-v5.snapshot`。如果这个文件已经存在，请先换一个文件名。

```bash
ros2 launch slam_robot_slam_3d custom_3d_exploration_simulation.launch.py \
  snapshot_path:="$HOME/.ros/slam_world-v5.snapshot"
```

小车会自己探索。看到“探索完成”后，等终端提示**快照保存成功**，再按一次
`Ctrl+C`。仿真退出后，在同一终端运行下面的命令，用刚保存的地图导航：

```bash
ros2 launch slam_robot_slam_3d custom_3d_navigation_simulation.launch.py \
  mode:=localization load_snapshot:=true save_on_shutdown:=false \
  initialization:=global snapshot_path:="$HOME/.ros/slam_world-v5.snapshot"
```

### 快照重定位

如果地图保存在默认位置，运行下面这条命令即可。它会在 `slam_world.sdf` 中启动小车，
自动判断当前位置，**不会改写地图**。

```bash
ros2 launch slam_robot_slam_3d custom_3d_navigation_simulation.launch.py \
  mode:=localization load_snapshot:=true save_on_shutdown:=false \
  initialization:=global
```

想换个起点测试，可以在命令末尾加上 `spawn_x:=2.925 spawn_y:=-1.125 spawn_yaw:=0.24`。
这三个参数只告诉 Gazebo 把车放在哪里，不会把答案告知定位器。
如果换了世界，请同时指定 `world` 和对应的 `snapshot_path`。程序能检查文件是否完整，
但无法判断这份地图是不是在当前世界建的。

**什么时候可以导航？** 在 RViz 里确认机器人出现在正确位置，激光点与地图上的墙体
重合后，点击 **Nav2 Goal**，在可通行区域按下鼠标并拖出目标朝向。

用 `initialization` 选择小车启动时如何确定位置：

| 你知道什么 | 选择 | 启动后怎么做 |
| --- | --- | --- |
| 不知道小车在哪 | `global` | 等待自动搜索。如果两个位置看起来太像，小车会停下重试。 |
| 知道大概位置 | `manual` | 在 RViz 点击 **2D Pose Estimate**，在小车所在位置按下鼠标，沿车头方向拖动。 |
| 小车还在上次保存地图的位置附近 | `resume`（不传参数时的默认值） | 从最后一个关键帧开始匹配。若小车已被搬走，改用 `global`。 |

三种模式都可以用 **2D Pose Estimate** 重新指定位置。人工输入会取代正在进行的搜索结果。
常见的 **0.60 m** 指的是 GICP 每次匹配最多能把预测位置修正多少，角度上限是
0.40 rad（约 23°）。它不是全局搜索半径，也不保证在这个距离内一定能匹配成功。

若小车一直不动，在另一个终端查看定位状态：

```bash
ros2 topic echo /custom_slam_3d/front_end_diagnostics --once
```

在输出中找到 `localization_state`，查看紧跟着的 `value`：

- `waiting`：等待你在 RViz 指定位置。
- `searching`：正在地图中搜索。若长时间没有结果，先核对地图，再手动指定位置。
- `verifying`：正在用新的激光扫描确认位置。默认连续 3 帧匹配成功后才允许导航。
- `tracking`：正在跟踪位置。确认地图与扫描对齐后可以发送目标。
- `lost`：连续 5 帧匹配失败。只有 `global` 会自动重新搜索。

**导航途中把车搬走了怎么办？** 用上面这条命令启动、在 RViz 点了一个目标后，
小车如果失去定位，会停车并放弃旧路线。Nav2 最多等 15 秒。定位恢复并连续稳定
0.2 秒后，它会从新位置重新规划，继续去原来的目标，不用再点一次。
如果等待超时，或你已经取消了导航，小车不会自行续走。确认位置正确后再发目标即可。
这项保护针对默认的单目标导航，不涵盖自定义行为树或多点巡航。

**停车保护从第一次匹配失败就开始**，不必等到 `lost`。如果连续 0.5 秒没有收到
定位状态或速度指令，速度控制节点也会发送零速指令。它只管这条启动命令下的 Nav2
输出，无法阻止其他程序直接向 `/cmd_vel` 发指令，也不能代替硬件急停。

### 继续在原图上建图

只有小车仍在上次保存地图的位置附近时才用这种方式。加载快照不会替你把 Gazebo
中的小车移回原位。下面的命令使用默认文件，正常退出时会更新它：

```bash
ros2 launch slam_robot_slam_3d custom_3d_navigation_simulation.launch.py \
  mode:=mapping load_snapshot:=true
```

若想保留原图，先复制快照，再用 `snapshot_path` 指向副本。
v1–v4 快照不能直接加载，也不能靠改名或修改版本号升级。请保留旧文件，
改用同一世界的 v5 快照，或重新建图。详见[版本沿革](archive/2026-12-19-milestones.md#自研-3d-快照格式沿革)。

### 自动定位怎样区分相似的位置

Scan Context 先从历史关键帧中找出外观相似的位置。为覆盖上次建图时小车没走过的地方，
程序还会在地图上搜索不同的位置和朝向，再用三维点云配准（GICP）逐一核对。
如果周围的几何结构不足以确定位置，就放弃该候选。

例如，走廊两侧的墙几乎一样，朝向相反时也可能匹配得很好。真正能区分方向的
可能是远处的一扇门。为避免近墙的大量回波掩盖远处的差异，程序把非地面点
按四个象限和每 2 m 一段的距离分组。点到地图的距离超过 0.15 m 时，该点得零分。
总分由各组的加权平均分（75%）和最差一组的得分（25%）组成，不足 20 点的组降低权重。

默认最高分至少为 0.65，且要比第二个位置高出至少 0.06。全局搜索时，
`global_search_count` 表示已完成的搜索次数。每次搜索结束后，诊断中的
`global_search_result` 会保留最近一次的结果：

- `ambiguous`：有两个位置都很像。把 `global_search_best_score` 和
  `global_search_alternate_score` 对照起来看，`global_search_separation_m` 是这两个
  位置相距多少米。若小车停在完全对称的房间里，反复扫描也未必能分辨。
- `insufficient`：没有找到足够可信的位置。先确认快照和当前环境是否一致。
- `candidate`：已选出待验证的位置。是否能导航仍以 `localization_state` 为准。

算法只搜索平面位置和朝向，计入激光量程所需的外围空间后，
搜索区域的长和宽均不能超过 400 m。测试结果见[已有地图定位](acceptance.md#已有地图定位)。

### 快照保存了什么

v5 为每个关键帧保留两份点云：一份用于匹配位置（默认体素 0.10 m），另一份用于生成
占据栅格（默认体素 0.05 m）。平面运动时，后一份只保留投影范围内能用来判断地面
和障碍物的回波；非平面运动时保留完整输入。

加载时会检查体素大小、投影高度、最大射线距离和运动模式是否与建图时一致。
程序还会把历史位姿统一转换到地图坐标系，以免把上一次优化产生的位置修正
误认为重启后小车走过的距离。文件写入与校验见[持久化说明](incidents.md#快照原子写入不等于持久化)。

### 固定包恢复回归

继续建图的回归用同一个固定包分两段运行：

```bash
ros2 run slam_robot_slam_3d snapshot_resume_regression \
  --bag "${SLAM_WS}/bags/structured_3d_reference" --split 240.0
```

测试先用前 240 秒的数据建图，调用与探索器相同的 `~/save_snapshot` 服务保存快照，
再重启前端，从第 240 秒继续回放。快照和两段报告都写入 `--report-directory`，
不改动用户目录中的默认快照。

为什么从第 240 秒切分？这份数据录了两圈，若在第 180 秒切分，保存前还没有回环。
测试要求保存前和重启后都至少成功提交一次位姿图优化，才能验证跨越重启时刻的约束。
如果没有满足这个条件，测试会报告失败并提示调整 `--split`。

两段轨迹使用同一套坐标对齐关系。若重启后再按第一帧重新对齐，位置跳变就会被抵消。
另外，包中的 `/tf_static` 只在开头出现一次，因此从中途回放时需要
`recorded_static_tf_publisher` 补发雷达安装位置和朝向。

要单独测试只读定位，运行：

```bash
ros2 run slam_robot_slam_3d snapshot_localization_regression \
  --bag "${SLAM_WS}/bags/structured_3d_reference"
```

第一圈已经覆盖了第二圈经过的区域。测试用前段生成的地图定位后段轨迹，
除了检查误差，还检查扫描匹配成功率，避免只靠轮速推算也能通过。
测试会记录整段运行中局部地图的点数是否变化，并在前后比较快照大小和 SHA-256，
确认文件内容没有改变。
2D 测试用的是另一个世界 `degenerate_corridor.sdf`。3D 走廊专门为 20 m 量程的
16 线激光雷达设计。与障碍物较多的 `structured_loop_3d.sdf` 不同，这里的小车在
走廊中段看不到尽头，很难只靠两侧平行的墙判断自己沿走廊走了多远。
前端每次插入关键帧时还会写入独立的长期全局关键帧库：其中保存注册/占据两份
传感器坐标系点云、时间戳、`x/y/yaw` 前端位姿、插值 `/odom` 预测、传感器
外参与协方差/退化诊断。它不参与实时 GICP 的目标构建，也不会因本地 12 帧
子图淘汰而丢失数据；`front_end_regression` 会检查诊断中的
`global_keyframes`、注册点数与占据点数。Scan Context、GICP 回环复核、局部子图
和三维全局地图只消费注册点云；高度感知二维栅格只消费占据点云。

当前已接入 Scan Context 风格的极坐标高度描述子检索：ring key 先筛选历史
候选，再按扇区循环位移比较完整描述子并输出预测偏航。候选必须跨过关键帧
间隔和累计行程门限；不能按当前估计位置排除历史帧，因为真正的闭环恰好会
回到历史位置附近。诊断会给出候选数量、最佳候选 ID、描述子/ring-key 距离和
预测偏航。描述子使用无量纲的归一化余弦距离；检索还使用
`loop_closure.scan_context.maximum_descriptor_distance` 过滤明显不相似的地点提议。
默认 `0.05` 由固定包真回环和重复走廊假回环 A/B 共同确定，这只是 GICP 前的廉价
质量门槛，不替代后续几何复核。

每个新关键帧的前 N 个地点候选会构建候选帧附近的全局关键帧子图，并以 PCL
GICP 复核。复核必须满足 GICP 的收敛、对应点、RMSE 与最大修正量门限，同时
满足最小扫描重叠率且不处于平移、平面或偏航弱几何状态；诊断保留验证数量、
接受数量、最佳验证状态与重叠率。检索与复核在单一后台任务中顺序执行；通过
复核的约束会排队给另一后台位姿图任务；每个当前关键帧最多保留最佳一条，两次
接受还必须满足 `minimum_constraint_keyframe_interval`。只有优化提交成功才更新
全局修正量，前端每帧用它计算 `map -> odom`。检索不按前端位置硬过滤；复核后才检查相对
运动的一致性，从而既允许数米漂移后的真实回环，也拒绝重复走廊中的巨大假修正。

专用 70 m 平行墙世界把端墙和少量锚点移出雷达量程，用下面的自动回归验证
严格弱几何段及进入/离开退化区的状态切换：

```bash
ros2 launch slam_robot_slam_3d corridor_3d_regression.launch.py
```

这与 2D 使用的 `degenerate_corridor.sdf` 是两套场景；3D 版本针对 20 m
量程和 16 线扫描单独设计，不用结构丰富的 `structured_loop_3d.sdf` 冒充
秩亏环境。

正常结构中的快速旋转与单侧轮胎打滑使用：

```bash
ros2 launch slam_robot_slam_3d front_end_motion_regression.launch.py \
  profile:=rotation

ros2 launch slam_robot_slam_3d front_end_motion_regression.launch.py \
  profile:=slip
```

两种 profile 都检查匹配接受率、真值误差、相对 `/odom` 劣化、退化误报、
意外子图重初始化、回调间隔和 P95。打滑 profile 还要求低摩擦实际造成可测
的里程计误差。

### 自研回环正反验收

正向验收回放结构化两圈固定包，并要求至少一次成功的后台图优化且零丢弃、零
后台异常：

```bash
ros2 launch slam_robot_slam_3d custom_3d_loop_regression.launch.py \
  bag:="${SLAM_WS}/bags/structured_3d_reference" rate:=1.0
```

负向验收仍运行 `corridor_3d_regression.launch.py`，要求弱几何段没有任何位姿图
提交。两者分别验证“真实闭环能进入后端”和“重复结构不会污染后端”。

### 复合启动冒烟回归

任何修改复合 launch、作用域、延迟事件处理器或启动参数后，先运行：

```bash
ros2 run slam_robot_slam_3d launch_smoke_check
```

它以无界面模式串行启动走廊前端、运动前端、自研固定包闭环、结构化 RTAB-Map、RTAB-Map +
Nav2、结构化数据录制六个入口。每个入口必须在关键节点连续在线 `60 s` 后
才通过；脚本检查启动日志中的作用域和子进程错误，并以独立进程组回收全部
子进程。数据录制的短暂 bag 输出位于临时目录，结束后自动清理。单独复测某个
入口时可用 `--profile structured_navigation`；默认超时和保持时长都可通过
`--startup-timeout`、`--hold-time` 调整。
首版 GICP、关键帧和局部子图参数由固定包、长走廊、快速旋转和打滑四类测试
共同约束；进入回环后端阶段后，修改这些参数必须复跑该集合。

## RTAB-Map 在线 3D SLAM

启动 3D 机器人、轮速 + IMU EKF、点云检查、RTAB-Map 和 RViz：

```bash
ros2 launch slam_robot_slam_3d rtabmap_3d_simulation.launch.py
```

另开终端驾驶：

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard \
  --ros-args -r cmd_vel:=/cmd_vel
```

RViz 的 `RTAB-Map Cloud` 显示累计三维地图；`Current 3D Scan` 显示实时
`/lidar_3d/points`。RTAB-Map 同时发布 `/rtabmap/map` 二维占据栅格，供
Nav2 使用。

默认 `reset_database:=true`，每次启动删除旧数据库并从新地图开始。正常退出
后数据库保存在 `~/.ros/rtabmap_3d.db`。继续已有地图时才使用：

```bash
ros2 launch slam_robot_slam_3d rtabmap_3d_simulation.launch.py \
  reset_database:=false
```

无界面运行：

```bash
ros2 launch slam_robot_slam_3d rtabmap_3d_simulation.launch.py \
  gui:=false rviz:=false
```

这是一台平面差速机器人，因此 RTAB-Map 强制轨迹为 `x/y/yaw` 三自由度。
该约束只作用于轨迹和 `map -> odom`，累计点云仍为三维；不能关闭后继续将
同一地图用于 Nav2，否则微小横滚/俯仰误差会把远处地面误标成障碍。

当前 Gazebo 点云没有逐点时间字段，不能做严格 deskew。因此该链路是低速
几何 ICP + 回环 + 位姿图基线，不是完整 LIO。详细参数与 QoS 约束见
[3D SLAM 包说明](../src/slam_robot_slam_3d/README.md)。

## RTAB-Map + Nav2 在线导航

一条命令启动在线建图和导航：

```bash
ros2 launch slam_robot_slam_3d rtabmap_navigation_simulation.launch.py
```

该入口不启动 Map Server 或 AMCL。RTAB-Map 发布 `map -> odom` 和实时二维
投影地图；Nav2 使用该地图做全局规划，并直接把 3D 点云送入局部体素障碍层。
RViz 同时显示累计 3D 地图、实时点云、二维栅格、代价地图和路径。

RGB-D 视觉建图与 Nav2 也有一条组合入口：

```bash
ros2 launch slam_robot_slam_3d rtabmap_rgbd_navigation_simulation.launch.py
```

它默认打开带方向性纹理的 `structured_loop_3d.sdf`，一次启动 Gazebo、轮速 + IMU
EKF、RGB-D 同步、RTAB-Map、Nav2 和导航 RViz。全局规划消费由深度图生成的
`/rtabmap/map`，局部体素层与碰撞监视器继续消费 `/lidar_3d/points`；这两种传感器
承担不同职责，是项目最终采用的松耦合架构，不做紧耦合融合。地图形成后使用 RViz
顶部 `Nav2 Goal`
在已知自由区设置目标，不需要 `2D Pose Estimate`。

该 RGB-D 组合入口默认使用 Nav2 的 Regulated Pure Pursuit（`0.20 m/s` 期望前进
速度），全局代价地图更新和单目标重规划均为 `4 Hz`，碰撞监视器仍保持原配置。
这些默认值不影响 2D、纯 LiDAR 或自研 3D。可用
`regulated_pursuit:=false responsive_replanning:=false max_forward_speed:=0.50`
复现原 MPPI 配置；对照原因见[验收记录](acceptance.md#结构化走廊障碍注入时机-ab)。

最终组合的无界面动态障碍验收使用：

```bash
ros2 launch slam_robot_slam_3d \
  rtabmap_rgbd_navigation_safety_regression.launch.py
```

回归默认使用历史场景 `slam_world.sdf`，可传入 `world_file:=structured_loop_3d.sdf`
测试与交互入口相同的世界。可用 `obstacle_offset_y:=3.0` 把障碍移出名义路线作为
负向对照。回归先用前向 RGB-D 扩图，再检查局部和全局
代价地图的标记时延、绕行、车体净空、终点误差及碰撞监视器介入次数。
可传 `monitor_state_topic:=/unused_monitor_state` 断开评分器的状态输入，验证
回归会提前非零退出，实际监视器与控制链不受这个参数影响。
净空和绕行使用仿真真值评分，代价地图按各自消息的时间戳和坐标系取样。
正常通过时输出 `VERDICT PASS` 并自动退出。

专用 RViz 同时显示 RGB、固定 `0.2–4.0 m` 灰度范围的深度图、RGB-D 累计彩色点云、
实时 3D LiDAR、二维地图、代价地图和路径。RGB-D 建图与组合导航默认保留共用的
`~/.ros/rtabmap_rgbd.db`；需要明确清空并重新建图时传 `reset_database:=true`。
切换世界时，建议用 `database_path` 指定另一份数据库，不混用不同世界的地图。

障碍物安全扫掠高度为 `0.05–0.45 m`：机器人含雷达总高 `0.35 m`，另留
`0.10 m` 余量。这个二维导航模型会绕开安全高度内的最大障碍外轮廓，同时
允许通过净空高于 `0.45 m` 的门洞。

需要单独调试 Nav2 时，先确保 RTAB-Map 已运行，再启动：

```bash
ros2 launch slam_robot_navigation online_slam_navigation.launch.py
```

地图形成后可检查二维栅格契约：

```bash
ros2 run slam_robot_slam_3d grid_contract_check
```

## 结构化世界与自动验收

手动在 3D 结构化世界中建图和导航：

```bash
ros2 launch slam_robot_slam_3d rtabmap_navigation_simulation.launch.py \
  world:=$(ros2 pkg prefix slam_robot_gazebo)/share/slam_robot_gazebo/worlds/structured_loop_3d.sdf
```

世界包含立体墙面、斜柱、高门洞和下细上粗柱。Gazebo 中可以拖动视角；RViz
使用可旋转 Orbit 视角。

两圈闭环建图回归：

```bash
ros2 launch slam_robot_slam_3d structured_loop_regression.launch.py
```

建图后继续执行 Nav2 高度语义验收：

```bash
ros2 launch slam_robot_slam_3d structured_navigation_regression.launch.py
```

完整验收要求：

- 形成真实 proximity 回环和非零全局修正。
- `map -> odom` 高度峰值不超过 `0.02 m`，横滚/俯仰不超过 `0.5°`。
- 机器人通过净空 `0.55 m` 的门洞。
- `0.07 m` 细底座上方的 `0.40 m` 柱帽按最大外轮廓进入代价地图。
- 真实轨迹与柱心保持至少 `0.55 m`，并产生至少 `0.25 m` 绕行。

自动回归默认无 Gazebo 和 RViz 窗口，这是为了减少资源占用；人工观察时使用
上面的手动启动命令。测量结果见 [性能与标定](performance.md)。

自研 3D online-SLAM 的动态障碍与完全封路安全回归共用一个入口：

```bash
# 可绕行的新障碍：必须感知、绕行并安全到达
ros2 launch slam_robot_slam_3d custom_3d_navigation_safety_regression.launch.py \
  scenario:=dynamic-obstacle

# 单门洞完全封死：必须明确无路、有限恢复并停稳
ros2 launch slam_robot_slam_3d custom_3d_navigation_safety_regression.launch.py \
  scenario:=blocked-road
```

人工观察可追加 `gui:=true rviz:=true`。两条可执行负向对照分别为
`obstacle_offset_y:=3.0` 与 `seal_offset_x:=1.5`，其预期是 launch 非零退出；它们用于
证明判据确实区分“路线上出现障碍”和“门洞真正封死”。动态绕行只统计障碍纵向站位
附近的轨迹，默认门限是机器人与障碍外接圆之和 `0.760 m`；横移负向对照必须让
`detour_observed` 本身失败，不能只靠代价地图未观察到障碍而失败。封路沿用专用单门洞世界，不在
开阔场景拼接多段视野外路障，避免代价地图清除不可见封口的已知边界。

## MOLA 纯激光里程计对照

```bash
ros2 launch slam_robot_slam_3d mola_lo_simulation.launch.py
```

该入口关闭 deskew，不生成伪造的逐点时间，也不使用真值、轮式里程计或 IMU
作为位姿输入。`use_imu_gravity:=true` 仅提供重力方向先验，不等同于完整
LIO。MOLA 输出局部里程计和局部点云，不提供与 RTAB-Map 等价的完整在线全局
SLAM 能力。

## 自主 Frontier Exploration

RTAB-Map 是成熟算法验收基线；自研链路已经完成点云预处理、GICP 前端、
弱几何退化处理、Scan Context + GICP 回环、后台位姿图、全局点云地图、二维
导航投影和版本化快照恢复。现有在线入口由自研 SLAM 独占 `map -> odom` 并
持续发布 `/map`，Nav2 继续使用 3D 点云局部避障；RTAB-Map 基线及其回归场景
继续保留用于同场景对照。

探索器从实时占据栅格提取自由区与未知区边界，按连通簇、障碍净距、信息增益
和机器人距离生成候选，再调用 Nav2 `ComputePathToPose` 过滤不可达候选并用
实际路径长度重评分。最终目标只通过 `NavigateToPose` 发送；探索器不发布
`/cmd_vel`。地图使在途目标不可通行时会取消并重规划，失败目标进入带过期时间
的空间黑名单。

自研 3D SLAM 完整入口：

```bash
ros2 launch slam_robot_slam_3d custom_3d_exploration_simulation.launch.py
```

默认沿用显式原点，便于复现历史基准。开启通用 SDF 安全随机出生：

```bash
ros2 launch slam_robot_slam_3d custom_3d_exploration_simulation.launch.py \
  world:=$(ros2 pkg prefix slam_robot_gazebo)/share/slam_robot_gazebo/worlds/large_warehouse.sdf \
  snapshot_path:="$HOME/.ros/large_warehouse-v5.snapshot" \
  random_spawn:=true spawn_seed:=42
```

`safe_spawn_sampler` 解析 SDF 的 collision，而不是 visual 或手写坐标清单。它先按
机器人外接圆 `0.336 m`（Nav2 footprint 多边形的外接圆，由契约测试锁定）加
`0.15 m` 平面余量膨胀障碍，再检查从地面到 `0.48 m` 的垂直扫掠区间（`0.03 m`
生成抬升 + `0.35 m` 机器人 + `0.10 m` 余量），因此低横梁会阻挡出生，高于扫掠体
的门洞不会被误杀。最后只保留参考原点所在的四连通自由区，批量采样还要求点间至少
相距 `2 m`（`spawn_minimum_separation` 可调）。

**能力边界写在契约里**，不是笼统的“任意 SDF”：

- **单层共面支撑面。** 以参考点所在平面为唯一可行驶层；与它高差超过可通过台阶
  （`0.025 m`）的薄平面几何一律降级为障碍并完整膨胀。因此齐平的分块地面连通，
  `0.08 m` 门槛是障碍，而 `0.70 m` 的门楣仍可从底下开过去——降级本身不阻挡，
  垂直区间才决定。参考点下方存在多个不同高度层时**明确拒绝**，不静默取最高层。
- **非静态模型按 SDF 初始位姿当障碍**，并额外加 `0.25 m` 余量。Gazebo 以 `-r`
  启动，采样完成到机器人生成之间动态物体可能已经移动，所以这只保证初始布局的
  保守避让，不预测运行后轨迹。需要更严时用 `--reject-non-static`（当前三个验收
  世界全静态，开启无代价）。
- **栅格范围由墙体决定**，取地面 ∩ 障碍包围盒外扩，并吸附到以世界原点为锚的
  格网，因此小于一格的墙体编辑不会平移全局格心。

采样器把整条记录以一行 JSON 输出（当前 `schema_version: 4`），除种子和位姿外还
包含 `parameters`（分辨率、外接圆半径、平面余量、整机高度、垂直余量、最小间距、
生成抬升、参考点、非静态额外余量、可通过台阶、栅格上限）、`world_parsing_policy`、
`world_geometry`、`support_resolution` 与 `sampling_bounds`。**复现位姿需要种子与
这整组参数**：其中任何一项变化都会改变安全格集合，进而改变同一种子给出的位姿。
`spawn_z` 是**相对参考地面的生成抬升**，不是绝对高度。

交互式启动把同一条记录以 `SAFE SPAWN RECORD ...` 打进日志，campaign 则把它整体
写入 `campaign_summary.json` 的 `spawn_sampling`；campaign 另外记录世界文件的
SHA256 与 `source_revision`（commit 与 `dirty` 标志），并**拒绝低于 schema 4 的
采样器**——接受旧记录等于继续放行"不完整却看起来可复现"的正式证据。

两条关于记录含义的限制：

- **SHA256 才是世界的内容标识，路径只是定位线索。**记录里的路径归一化为
  `package://slam_robot_gazebo/worlds/xxx.sdf`，无法识别为包内资源时退化为裸
  文件名；绝对路径不写入，因为它指向个人目录或 `install/` 这种构建产物位置。
- **`source_revision` 是定位源码的线索，不是复现保证**：C++ 节点从 `install/`
  运行，构建时间早于运行时间，因此工作区干净并不证明当时跑的二进制就由该提交
  编出。

连续若干周期没有未拉黑的可达 frontier，或连续到达目标但已知自由区不再增长，
且已知自由单元达到下限后，节点发布 `/frontier_explorer/complete=true`，并调用
自研 SLAM 快照服务保存到 `snapshot_path`（默认 `~/.ros/custom_slam_3d.snapshot`）。
不可达候选会进入长于导航超时的空间黑名单，避免多个永久不可达的残余边界循环轮换。
成熟基线使用同一探索器，地图输入切换到 `/rtabmap/map`，由 RTAB-Map 自行保存数据库。

探索器仍保留 `exploration_seed` 与近优候选随机选择机制，但当前正式配置把
`selection_top_score_band_fraction` 设为 `0.0`，所以总是选择评分最高的可达候选。
固定 `spawn_seed` 可以复现采样条件，不能保证动态轨迹逐帧一致。近优选择的历史对照
见[原始实验](archive/performance-chronicle.md#选择规则的处置与-softmax-的实际上限)。
探索完成时终端和 RViz 会立即提示，快照保存成功后再提示可以按 `Ctrl+C`，仿真
不会自动退出，以便继续检查最终地图。若 Gazebo 在探索完成前被关闭或异常退出，
公共仿真 launch 会终止其余节点。Nav2 持续不可用并超过宽限期后，探索器会
发布 ERROR 诊断并显示 `EXPLORATION ABORTED`，不发布 `complete=true`，不触发完成保存。
注意探索入口另有**退出保存**：即使中止，正常关闭时也可能写入部分地图。
保留旧图请在启动前指定独立文件，见[快照保存与恢复](#自研快照保存与恢复)。

二维导航投影只将 `0.05–0.45 m` 高度带内的回波写成障碍；低于带下限的地面回波
只提供射线自由空间证据，高于带上限的回波不投影，避免二维地图错误清除低处障碍。
常规建图仅增量整合新关键帧；仅在位姿图回环提交或快照恢复后，以分批全量重建
修正过的地图。

自研投影内部保留概率栅格，并把它单独发布到
`/custom_slam_3d/occupancy_probability` 供诊断；`/map` 则始终是 Nav2 可消费的
三态 `-1/0/100` 栅格。默认自由阈值为 25：三次独立自由射线后可通行；介于
自由和占据阈值之间的部分证据保持未知，绝不会被探索器猜成自由空间或障碍物。
每个新全局关键帧都会请求一次增量投影更新，避免把探索决策建立在旧地图上。

探索回归必须先收到本次运行的 `complete=false` 和地图，才接受 `complete=true`，
从而隔离 DDS transient-local 的历史完成消息。自研回归默认使用
`structured_loop_3d.sdf`（与交互入口的 `slam_world.sdf` 不同），要求至少
60,000 个自由单元、50 m 行程；其余世界门限见[分场景配置](../src/slam_robot_slam_3d/config/exploration_world_profiles.yaml)。
快照服务不可用或保存失败也判失败。规划、导航和取消请求分别有墙钟看门狗。
历史基准与旧门限见[阶段归档](archive/2026-12-19-milestones.md#探索门限的历史基准)，
当前批次见[验收记录](acceptance.md#frontier-exploration)。

```bash
ros2 launch slam_robot_slam_3d rtabmap_3d_exploration_simulation.launch.py
```

无界面自动回归分别为：

```bash
ros2 launch slam_robot_slam_3d frontier_exploration_regression.launch.py
ros2 launch slam_robot_slam_3d rtabmap_frontier_exploration_regression.launch.py
```

回归默认从固定出生点开始，也可由 campaign 为每轮注入预生成的随机安全位姿；
它检查至少一个导航目标成功、自由区增长、
真值行程、导航恢复预算、失败/成功目标预算、Collision Monitor 触发和进程级错误；
自研链路还限制地图已知区的宽、高、包围盒面积和子图重启次数，并检查探索完成后
快照服务能够成功保存。单圈探索不强制出现回环；正向召回由
`custom_3d_loop_regression.launch.py` 的固定包双圈回归负责。

三个世界各跑 5 次随机出生的活动验收命令示例：

```bash
ros2 run slam_robot_slam_3d exploration_campaign \
  --runs 5 --minimum-evaluable-runs 4 --random-spawn \
  --world /absolute/path/to/structured_loop_3d.sdf \
  --world-profile structured_loop_3d --campaign-seed 2026081201 \
  --log-directory campaign_logs/structured
```

`slam_world` 和 `large_warehouse` 分别改用同名 profile。摘要记录 SDF SHA-256、
实际种子、每轮出生位姿和最小点间距。Gazebo 若在评分前因 WSL D3D12/GLX 初始化
失败，campaign 会立即清理并记为 `INFRA_UNSTABLE`，不会让 Nav2 空等总超时。

## 项目范围收口

最终 RGB-D 导航入口采用松耦合职责分工：RTAB-Map 使用 RGB-D 与轮速 + IMU
`/odom` 完成建图和定位，其深度二维地图供 Nav2 全局规划；3D LiDAR 不进入
RTAB-Map，只供 Nav2 障碍层和碰撞监视器使用。现有
`rtabmap_rgbd_navigation_simulation.launch.py` 即为最终组合入口，而非等待融合的
临时对照。

自研 3D LiDAR SLAM 和 RTAB-Map 纯 LiDAR 入口继续独立保留。当前不再接入视觉
回环候选、视觉几何约束、RGB-D 补充障碍或双目，也不计划融合 2D 与 3D LiDAR。
完整 LIO 仍需要当前 Gazebo 点云不具备的逐点时间数据，因此同样不在当前范围。
