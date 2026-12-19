# 验收记录

本页回答“每条链路凭什么算通过”。启动命令与操作流程见各工作流；性能数值见
[性能与标定](performance.md)，故障归因见[工程事件](incidents.md)。原始逐日表格和
所有历史上下文仍保留在[性能历史档案](archive/performance-chronicle.md)。

## 验收原则

- 验收评分与待测估计链路隔离；真值可用于测试控制与评分，不得注入定位器。
- 同一条 `map -> odom` 同时只能有一个发布者。
- “能启动”不是验收：需要检查话题、TF、运行期事件、地图契约和结果退出码。
- 可重复的活动验收使用版本库内 JSON 摘要；历史临时日志会明确标注不可复核。

## 2D 官方与自研链路

2D 官方基线完成 SLAM Toolbox 建图、地图自动保存、Map Server、AMCL 与 Nav2。
自研链路完成扫描匹配、关键帧局部子图、后台回环、Ceres 位姿图和优化射线重放。

自研 2D 的验收覆盖 12.57 m 两圈闭环、三档原地旋转、25 m 退化走廊、50 m
走廊往返、重复结构、155.2 m 大场景和固定 MCAP 重放。每类均检查误差、前端
间隔、回环/重建事件以及严重日志；走廊还要求物理弱几何中段的退化检出率，正常
旋转与闭环则要求零退化误报。详见[历史档案](archive/performance-chronicle.md#性能优化)。

## 成熟 3D 基线与结构化导航

MOLA 用作纯 LiDAR 里程计对照；RTAB-Map 作为 ICP、proximity 回环、位姿图和
二维导航投影的成熟基线。RTAB-Map + Nav2 的结构化世界回归要求：

- 3D 点云地图、二维投影和 `map -> odom` 均可用；
- 平面机器人约束下 `map -> odom` 的高度、横滚、俯仰受限；
- 下细上粗柱按上部轮廓绕行；净空足够的高门洞允许通过；
- 目标到达、碰撞与恢复预算、进程收尾均被记录。

首次接口烟雾、两圈回归和高度语义导航的完整结果见
[历史档案](archive/performance-chronicle.md#rtab-map-在线-3d-slam-集成烟雾验收)。

## 自研 3D 前端、回环与全局地图

自研 3D 前端的受控回归覆盖固定输入、快速旋转、打滑和弱几何长走廊。弱方向
处理要求降低纵向漂移且不冻结正常二维几何；回环后端要求 Scan Context 检索、
GICP 复核、后台 SE(2) 图优化和地图重建均完成，而不阻塞 10 Hz 前端。

完整固定包验收确认：输入、真值与静态 TF 可独立重放；回环、地图、路径均由当前
代码重新生成；验收同时检查回环提交、地图重建、误差、前端间隔与严重日志。
详情见[历史档案](archive/performance-chronicle.md#自研-3d-闭环完整固定包验收)。

## 已有地图定位

这组测试要回答的是：**不给机器人起点坐标，它能在已有地图上找到自己吗？**
[逐次结果](results/2026-12-19-relocalization.json)记录了 2026-12-19 的起点、地图摘要和误差。

建图时小车从世界原点出发，航向为零。测试时只把起点传给 Gazebo，不传给定位器。
评分时直接比较估计位置和仿真真值，**不按第一帧重新对齐**，否则起点偏差会被抵消。

每轮限时 60 秒，按实际时间计。估计与真值的时间差不能超过 35 ms。最后 3 秒内
至少要有 4 个样本，覆盖至少 2 秒，相邻样本间隔小于 0.8 秒。每个样本的位置误差
不得超过 0.20 m，航向误差不得超过 5°。3D 测试还会在扫描时刻检查 Nav2 使用的
`map → base_footprint` 变换和激光定位结果，并比较测试前后快照的 SHA-256。

| 场景 | 结果 | 观察 |
| --- | --- | --- |
| 2D AMCL，slam_world，17731 | 3/3 | 全局初始化后原地旋转 14 s；末段最大 0.041 m / 1.13°（向上取整） |
| 3D 手动，structured_loop_3d | 1/1 | 先指定一个地图外的位置，确认系统报告 `lost`，再给出大致位置。恢复后误差在 0.0031 m / 0.025° 以内 |
| 3D 自动，开发用种子 17733、18001 | 18/18 | 每个世界 6 次，包含之前超时的走廊起点 |
| 3D 自动，独立验证种子 18222 | 9/9 | 每个世界 3 次。从测试程序启动到确认位置用了 3.65–5.66 s，末段最大误差为 0.0057 m / 0.046° |
| 3D 搬移，slam_world，18000 | 1/1 | 在 Nav2 控制小车原地旋转时，将它搬走 8.11 m。搬移后 0.53 s 确认定位丢失，1.10 s 后重新定位 |

搬移后第 0.35 秒到取消旋转指令之间，`/cmd_vel` 收到 7 条零速命令。
这证明导航输出已被阻断，不能据此推算实际刹车距离。另有独立测试检查小车在启动、
跟踪、丢失定位和恢复后的速度输出，以及仿真时钟冻结、定位消息中断时能否停车。

为检查原来的恢复方式是否仍可用，测试还加载了一份以前保存的 v5 快照，从录制数据的
第 240 秒继续回放 30 秒。296 次匹配全部成功，关键帧保持 393 个，已知栅格保持
79,367 个。这次抽测不能替代下面的完整回放测试。

**开发时遇到的问题：**

- 2D AMCL 使用似然场模型时，曾把车头方向认反，误差接近 180°。仅增加粒子数没有
  解决问题，改用 `beam` 后同组起点通过。复测时还有一次地图服务器卡在配置阶段，
  AMCL 未激活导致超时。脚本现在会检查激活状态，但这不能消除启动故障。
- 自研 3D 在两批开发测试中各有一个走廊起点超时。改用[分组评分](3d-workflows.md#自动定位怎样区分相似的位置)
  后，这两个起点都通过了。单元测试还验证了遇到两个完全相同的房间时，系统会拒绝
  做出选择。不过，实际搜索只会比较有限个候选位置，仍可能漏掉相似位置而误判。
  这些结果不能用来估算任意地图上的成功率。

复测在已加载工作区的仓库根目录运行，使用独立且空闲的 ROS 域和新的输出目录。
先准备各世界的 v5 快照：structured_loop_3d 按[固定包恢复回归](3d-workflows.md#固定包恢复回归)
使用前 240 s 建图；另两张分别用 `frontier_exploration_regression.launch.py` 指定同名
`world_profile`、对应 `world` 和独立 `snapshot_path`，不启用随机出生。
下例约定将文件按世界名保存在 `$SNAPS` 中，例如 `slam_world.snapshot`。
该目录为本地生成物，不随 Git 分发。定位测试会在新目录写入日志和 results.json。

```bash
export ROS_DOMAIN_ID=105
SNAPS="$PWD/snapshot_localization_reports/relocalization"
REPORT=$(mktemp -d)
python3 tools/localization_regression.py --output "$REPORT/amcl"
python3 tools/localization_gate_probe.py
python3 tools/localization_regression.py --mode manual --runs 1 --world structured_loop_3d \
  --snapshot "$SNAPS/structured_loop_3d.snapshot" --hint 17.5 -0.15 0.50 --output "$REPORT/manual"
python3 tools/localization_regression.py --mode global --kidnap --runs 1 --seed 18000 \
  --snapshot "$SNAPS/slam_world.snapshot" --output "$REPORT/kidnap"
for world in slam_world structured_loop_3d large_warehouse; do
  python3 tools/localization_regression.py --mode global --world "$world" --runs 3 \
    --snapshot "$SNAPS/$world.snapshot" --seed 18222 --output "$REPORT/$world"
done
```

### 两个房间看起来一样怎么办

在 `twin_rooms.sdf` 中，两间房通过一道门相连。去掉东侧房间里的方柱后，
绕门中心旋转 180°，墙、货架和门都会重合。测试从相互对称的两个位置分别启动，
只把出生位置交给 Gazebo。两版场景分别让小车从原点向前开约 8 m 建图，再用
对应的 v5 快照只读定位。[逐次记录](results/2026-12-19-twin-rooms.json)含起点、候选分数、
地图摘要和误差。

| 场景 | 两个候选的分差 | 实测结果 |
| --- | ---: | --- |
| 没有方柱 | 0.035–0.038 | 两个起点各搜索 4 次，都没有贸然选定房间。给出粗略人工初值后，两边都能定位。 |
| 东侧有方柱 | 0.319–0.321 | 两个起点都在第一次搜索中选对房间，无需人工提示。 |

默认分差门限是 0.06。对称场景要求每次都有两个得分至少 0.65、相距超过 7 m
的候选。等待期间不能发布激光位姿或 `map → odom`。测试关闭 Nav2 自动启动，
在速度保护节点的输入端连续发送 12 条 0.1 m/s 的指令。两个起点各收到 38 条
零速输出，真值位移均不超过 1 cm。随后才模拟 RViz 给出房间中心和大致朝向。

定位成功后按上面的标准检查激光位姿和 `map → base_footprint`。四次测试的末段
最大位置误差均小于 5 mm。这是原地定位结果，不能用作行驶精度，也不能说明
旧地图能适应新增或移走的障碍。

在仓库根目录编译并加载工作区后，选用空闲的非默认 ROS 域。下列命令会分别建图、
保存快照、从两边启动并评分，日志和结果写在各自的输出目录，不覆盖默认快照。

```bash
export ROS_DOMAIN_ID=105
REPORT=$(mktemp -d)
python3 tools/twin_room_regression.py --symmetric --output "$REPORT/symmetric"
python3 tools/twin_room_regression.py --output "$REPORT/landmark"
```

### 导航途中搬移机器人

**定位恢复了，原来的导航目标还在吗？** 修复前不一定在。种子 18000 的测试中，
定位器暂停发布 `map → odom`，控制器查不到所需时刻的变换，Nav2 中止了目标。
小车在搬移后 1.13 秒就找回了位置，却停在离目标 4.49 m 的地方。

现在，自研 3D 只读导航在定位不可靠时会停止跟踪旧路线，保留单个 `NavigateToPose`
目标，等待最多 15 秒。第一条恢复的 TF 时间戳比扫描晚 0.10 秒，马上规划可能用到
搬移前后两个位置之间的插值。因此行为树会再等 0.20 秒的连续定位数据，再重新算路。
独立的速度保护仍然生效。插件测试还覆盖等待超时、取消和仿真时钟冻结。

在 `slam_world` 中从随机起点自动定位，向地图原点发一次目标，朝向为零。车开出至少
0.8 m 且仍在向前行驶时，把它移到第二个采样点。不取消、不重发目标，不给定位器提示。
下表的时间均从真值首次出现位置跳变开始计，按实际时间计算。

| 种子 | 搬移距离 | 找回位置 | 新路径发布 | 重新起步 | 终点位置误差 |
| --- | ---: | ---: | ---: | ---: | ---: |
| 18000 | 4.97 m | 1.03 s | 1.24 s | 1.29 s | 7.4 cm |
| 18001 | 4.54 m | 1.17 s | 1.38 s | 1.48 s | 0.3 cm |
| 18002 | 4.97 m | 1.09 s | 1.30 s | 1.37 s | 2.7 cm |

三组都通过了。新路径起点距实际停车位置不超过 2.9 cm，快照未改写。种子 18000
不搬移的对照组也到达了终点。[逐次结果](results/2026-12-19-navigation-recovery.json)
包含修复前的失败记录。这是单个世界的功能验证，不代表任意场景的成功率。

验收同时检查三件事：

- **先停稳。** 从搬移后 0.35 秒到定位恢复，速度命令必须为零。底盘从 0.5 m/s
  按 0.8 m/s² 制动需要 0.625 秒，因此另查真值：恢复前最后 0.2 秒内位移小于
  2 cm、转角小于 0.05 rad。搬移后的最大滑行距离不得超过反应距离加制动距离
  再加一格地图余量（合计约 0.38 m）；实测最多滑行了 0.217 m。
- **先算路，再起步。** 首条新路径必须从实际停车位置 0.20 m 内出发、指向原目标。
  全程用真值和 SDF 障碍物核对半径 0.336 m 的车体外接圆，最小净空超过 0.22 m，
  碰撞监视器未触发。这是仿真采样检查，不是连续碰撞检测。
- **原目标成功。** 每轮限时 120 秒，原动作必须成功并停稳。终点真值允许偏差为
  0.35 m、0.30 rad（Nav2 容差 0.25 m、0.25 rad，另留 0.10 m、0.05 rad）。
  最后还要通过上面的定位误差检查。

先重新编译 `slam_robot_navigation` 并加载工作区，沿用上面的 `SNAPS`、`REPORT`：

```bash
colcon build --symlink-install --packages-select slam_robot_navigation
source install/setup.bash
python3 tools/localization_regression.py --mode global --navigate --runs 1 --seed 18000 \
  --snapshot "$SNAPS/slam_world.snapshot" --output "$REPORT/normal"
for seed in 18000 18001 18002; do
  python3 tools/localization_regression.py --mode global --navigate --kidnap --runs 1 \
    --seed "$seed" --snapshot "$SNAPS/slam_world.snapshot" --output "$REPORT/move-$seed"
done
```

## 快照恢复与只读 localization

快照恢复验收分开验证两种语义：

- `mapping`：存档、重启、恢复后继续追加关键帧和地图；
- `localization`：恢复整张全局点云作为匹配目标，禁止关键帧、局部地图、位姿图
  和快照文件写入。

`mapping` 恢复以固定包 240 s 处切分录制与恢复两段，结果 JSON 为
[`2026-08-11-snapshot-resume.json`](results/2026-08-11-snapshot-resume.json)。

`localization` 固定包两圈验收 v5 为 `11/11`：匹配接受率 `1213/1213`，接缝
峰值 `0.013128980774705309 m / 0.07628954263957714°`，恢复地图的已知格与保存时
一致，快照 `(大小, SHA-256)` 不变。结果 JSON 为
[`2026-09-02-snapshot-localization-v5.json`](results/2026-09-02-snapshot-localization-v5.json)；
校验和尾部引入前的 v4 基准为
[`2026-08-12-snapshot-localization.json`](results/2026-08-12-snapshot-localization.json)。
两次的位置误差、峰值误差和栅格计数逐位一致（`peak_position_error_m` 同为
`0.013128980774705309`，`restored_known_cells` 与 `final_known_cells` 同为
`79367`）；只有接缝偏航峰值因接缝采样点数不同（`678` / `715`）在第七位小数上有
差异。据此可以认为 v5 只增加了持久化，没有改变估计本身。

## 自研与成熟基线的可比对照

对照不是验收判据，但它决定“自研是否够好”能否被回答。固定包上开回环累计各六趟，
以录制里程计为对照；首批还各自关闭回环三趟隔离前端。结论是：开回环时 RTAB-Map 的
位置 RMSE 为自研的 `2.25x`–`4.43x`，隔离前端后为 `13.42x`–`17.47x`；自研的精度
不来自回环，RTAB-Map 的
几乎全部来自 proximity 检测。结果 JSON 为
[`2026-09-03-stack-comparison-distribution.json`](results/2026-09-03-stack-comparison-distribution.json)，
完整进程资源复测为
[`2026-09-03-stack-resource-validation.json`](results/2026-09-03-stack-resource-validation.json)，
被它取代的单次运行版本为
[`2026-09-03-stack-comparison.json`](results/2026-09-03-stack-comparison.json)。

结论限于 `structured_loop_3d` 这一条闭合两圈轨迹：没有重访的路线不会触发回环，因此
不能据此断言任意场景下的排序。

## Frontier Exploration

探索器只通过 ComputePathToPose 与 NavigateToPose 调度 Nav2，不直接发布速度。
验收检查覆盖、地图边界、目标/恢复预算、碰撞、子图重初始化、快照保存、位姿图和
地图系位姿误差。Nav2 依赖失活必须进入可分类 fault，而不能伪装成探索完成。

三世界随机出生的两批结论必须分开读：

| 批次 | 作用 | 结论 |
| --- | --- | --- |
| 2026-08-12 标定 | 用于设定 profile 门限 | 15/15 自洽；不是独立证明 |
| 2026-08-12 独立验证 | 新 seed、完成几何整改后验证 | 三世界各 5/5 `ACCEPTED`，共 15/15 |

标定批次结果分别见
[structured](results/2026-08-12-random-spawn-structured-campaign.json)、
[slam_world](results/2026-08-12-random-spawn-slam-world-campaign.json) 与
[large_warehouse](results/2026-08-12-random-spawn-large-warehouse-campaign.json)；
独立验证结果分别见
[structured](results/2026-08-12-verification-structured_loop_3d-campaign.json)、
[slam_world](results/2026-08-12-verification-slam_world-campaign.json) 与
[large_warehouse](results/2026-08-12-verification-large_warehouse-campaign.json)。
活动验收的设计、标定限制和门限解释见[验证方法](methodology.md)。

## 动态障碍与完全封路

两个场景的判据相反，必须分开读。可绕行的动态障碍要求到达目标且无碰撞；完全封路要求
目标**不**被到达、机器人安全停下。后者通过不需要新的 verdict 类别：
`PASS`/`FAIL`/`INFRA_UNSTABLE` 已分区完备，“正确地失败”是封路场景的通过判据。

2D 封路验收在 `blocked_road_world` 中进行，其死胡同只有一个 `1.1 m` 门洞。九项检查全部
通过：规划器给出 `NO_VALID_PATH`（`error_code=208`）、`30.1` 秒内结束（预算 `180` 秒）、
末速 `0.000 m/s`、中心到封口最小距离 `1.080 m`，扣除机器人 `0.336 m` 外接圆后净空
`0.744 m`、门洞缺口 `0.00 m`、恢复 15 次（下限 1、上限 18）、碰撞监视器介入 0 次。
结果 JSON 为
[`2026-09-03-blocked-road.json`](results/2026-09-03-blocked-road.json)。

同一份结果记录了可执行负向对照：以 `seal_offset_x:=1.5` 把封口移开门洞、其余不变，
launch 返回非零，且 `goal_not_reached`、`blockage_perceived`、
`planner_reported_no_path`、`robot_at_rest` 和 `recovery_floor` 五项核心检查同时失败。
没有它，通过只能说明这次跑成了，不能说明判据在区分什么。

自研 3D 使用同一套评分器、但在两个不同世界完成 online-SLAM + Nav2 验收：动态箱体在
`slam_world` 中运行，完全封路在专用单门洞 `blocked_road_world` 中运行。动态箱体在
局部/全局代价地图中的标记时延为 `0.280 / 1.544 s`，机器人 `14.9 s` 到达，障碍净空
`0.309 m`、绕行偏移 `1.146 m`、终点误差 `0.174 m`，零恢复、零碰撞；完全封路在
`30.9 s` 内自行结束，规划器返回 `NO_VALID_PATH`，末速为零，恢复 16 次，封口净空
`1.629 m`，零碰撞。把动态障碍横移 `3.0 m` 或把封口横移 `1.5 m` 时，两条负向对照
均按预期 `FAIL` 并非零退出。结果见
[`2026-09-03-custom-3d-navigation-safety.json`](results/2026-09-03-custom-3d-navigation-safety.json)。

该结果记录使用旧的全程最大偏移 `0.35 m` 判据；代码随后改为障碍局部 `0.760 m`
几何判据。记录中的 `1.146 m` 数值超过新门限，但旧日志无法还原局部观察窗口，因此它
仍是历史验收而不是新判据的独立运行证据。新判据的正向运行得到障碍局部偏移
`1.159 m` 并通过；障碍横移 `3.0 m` 后偏移仅 `0.240 m`，且
`obstacle_on_nominal_route=false`，因此 `detour_observed` 与两项局部感知检查一起失败。
结果见
[`2026-09-04-custom-3d-dynamic-detour.json`](results/2026-09-04-custom-3d-dynamic-detour.json)。

结论仍不适用于超出机器人单次视野的封路，原因见
[工程事件](incidents.md#代价地图会忘记看不见的封路)。

## RGB-D 传感器数据契约

RGB-D 基础验收不评价视觉 SLAM 精度，只证明 RGB-D 链路收到的数据在时间、空间和
消息层面可用。默认无界面回归检查 RGB/Depth 尺寸与编码、两路 CameraInfo、平均
与中位节拍、P95 间隔、同时间戳配对、有限深度范围、optical TF 和点云开关语义。

本机 `640 × 480 @ 30 Hz`、`0.20–6.00 m` 的三次 180 帧长窗口中，RGB/Depth
平均频率分别落在 `27.253–30.298/29.460–30.298 Hz`，中位频率均为
`31.25 Hz`，P95 帧间隔不超过 `0.068/0.036 s`，时间戳配对率为
`97.2%–100%`，每次十三项检查全部通过。第三次在显式大消息 DDS profile 接入后
执行；它证明配置没有破坏数据契约，但单次前后结果不足以证明性能提升来自 DDS。
显式桥接完整彩色点云后，点云接口及其时间/字段契约仍
正确，但 RGB/Depth 平均频率降为 `22.984/19.862 Hz`，因此稠密点云只属于调试
契约，不属于默认 30 Hz 性能契约。完整记录见
[`2026-09-03-rgbd-sensor-contract.json`](results/2026-09-03-rgbd-sensor-contract.json)。

静态传输契约还要求 RGB-D 大消息 writer 使用能至少容纳四个最大组织化点云样本
的 Fast DDS SHM 段、保留 UDPv4，并且不得让通用小消息 bridge 承担该 profile。
测试同时验证环境中已有的操作者 profile 不会被项目默认值覆盖。这复用了 climbot
已经定位过的“大样本分片耗尽默认 SHM 段”经验，但不把 climbot 的偶发停顿数据冒充
成本项目的动态故障证据。

## RTAB-Map RGB-D 在线基线

两次短程仿真测试都使用官方 `rtabmap_sync/rgbd_sync`、外部轮速 + IMU `/odom` 和
`rtabmap_slam/rtabmap`。同步后的 `/rtabmap/rgbd_image` 在 60 帧窗口稳定为
`30.298 Hz`；机器人执行直行、旋转和再次直行后，RTAB-Map 到达节点 `78`，数据库
为 `7,835,648 bytes`。`map -> odom` 可查询，且深度生成的 `/rtabmap/map` 通过
现有栅格契约：`178 × 144 @ 0.05 m/cell`、已知 `9697`、自由 `9424`、占据
`273` 个单元。

这证明在线同步、视觉关键帧、数据库、TF 和深度投影链路已接通；短路线没有形成
视觉回环（`loop_closure_id=0`），因此不能把本节当作回环召回、定位精度或完整
场景覆盖验收。机器关闭阶段仍出现项目已知的 Gazebo Sim `exit -11` teardown
现象，算法与评分节点在此之前已正常结束且无残留进程。结构化记录见
[`2026-09-03-rtabmap-rgbd-smoke.json`](results/2026-09-03-rtabmap-rgbd-smoke.json)。

固定输入的数据契约首先由一圈 `185.288 s / 71.6 m` 多传感器包验证：RGB、Depth、
两路 CameraInfo 与 3D LiDAR 均为 `1853` 帧，尺寸、编码、内参、frame 与精确公共
时间戳均通过检查。单圈路线只回到起点而没有以相同朝向再次走过同一路段，因此它是
传输契约样本，不是视觉回环正样本。

正式固定输入验收改用带方向性墙面纹理的两圈包：`360.608 s / 143.136 m`，RGB、
Depth 与 LiDAR 均为 `3607` 帧。RTAB-Map 的 `721` 帧诊断中，`626` 帧观测到视觉词，
接受 `178` 次视觉回环和 `280` 次空间邻近约束；位置 RMSE/峰值/末端误差为
`0.271/0.699/0.062 m`。同一包内输入里程计的 RMSE/末端误差为 `0.642/1.263 m`，
因此该次结果证明视觉图优化确实修正了自身输入漂移。处理 P95 为 `82.773 ms`，
平均 CPU `30.9%`，峰值 RSS `1272.8 MiB`；七项硬判据全部通过。纹理只改变视觉
材质，没有改变碰撞和 LiDAR 几何。结果见
[`2026-09-03-rtabmap-rgbd-fixed.json`](results/2026-09-03-rtabmap-rgbd-fixed.json)，
数据契约见
[`2026-09-03-structured-rgbd-dataset.json`](results/2026-09-03-structured-rgbd-dataset.json)。

完整在线验收在 Gazebo 中现场生成默认 `640 × 480 @ 30 Hz` RGB-D，并让机器人主动
行驶两圈。轻量 CameraInfo 计数为 `11079`，按消息时间戳实测 `30.304 Hz`；驾驶器
8/8 航点完成，17 项路线、闭环、地图、TF 和运行时检查全部通过。RTAB-Map 接受
`134` 次视觉回环与 `205` 次空间邻近约束，位置 RMSE/峰值/末端误差为
`0.093/0.218/0.031 m`，航向 RMSE `0.441°`。同次输入里程计为 `0.237/0.416 m`
（RMSE/末端），满足漂移改善判据。

在线处理均值/P95 为 `27.866/64.734 ms`，`rgbd_sync + rtabmap` 平均 CPU
`31.2%`、峰值 RSS `1085.0 MiB`，数据库 `190.2 MB`；地图含 `73027` 个自由格和
`3516` 个占据格。八项在线汇总判据全部通过。判定完成后的 Gazebo `exit -11` 属于
已知 teardown 现象，发生在结果落盘和算法节点退出之后，不计作运行期通过。记录见
[`2026-09-03-rtabmap-rgbd-online.json`](results/2026-09-03-rtabmap-rgbd-online.json)。

最终组合入口还完成了动态障碍端到端验收。前向 RGB-D 先以三个已知自由区目标渐进
建图并返回原点，随后在不改变公共动态障碍几何和判据的前提下导航到 `(-4,-1)`。
三个预建图目标全部成功；正式导航 `15.1 s` 到达，3D LiDAR 在局部/全局代价地图
中的标记时延为 `0.160/0.320 s`，车体净空 `0.239 m`、障碍局部绕行偏移
`1.133 m`、终点误差 `0.137 m`，零恢复、零碰撞监视器介入。RTAB-Map 的
`map -> odom` 容差在该次运行中为 `0.60 s`。结果见
[`2026-09-04-rtabmap-rgbd-lidar-navigation.json`](results/2026-09-04-rtabmap-rgbd-lidar-navigation.json)。

这项组合验收不替代上面的两圈视觉精度与资源验收；它补齐的是同一进程组合中
“RGB-D 在线建图/定位 + 3D LiDAR 动态避障”的安全行为证据。

2026-12-05 使用 RTAB-Map ROS `0.23.13` 复测时，`slam_world` 与
`structured_loop_3d` 均出现预建图阶段的 TF 未来外推。探针记录到
`odom -> base_footprint` 持续更新，而 `map -> odom` 暂停发布。
将 RTAB-Map 容差试调到 `1.0 s` 后仍复现，已恢复 `0.60 s`。
未打补丁时的正向复测和偏移负向对照均在障碍注入前退出。

随后同步采样系统时间、单调时间和仿真时间，捕获系统时钟回拨 `2.356 s` 后 TF
停更并触发 Nav2 中止。RTAB-Map 的 TF 线程用 `rclcpp::Rate` 按系统时间等待，
消息时间戳则跟随仿真时间。将该线程改为按单调时钟等待的 `rclcpp::WallRate`，
保持原有时间戳与 TF 发布者，见[构建方法](getting-started.md#wsl2-下-rtab-map-的-tf-时钟修复)。

修复版在默认交互世界 `structured_loop_3d` 跨过 `1.904 s`、`1.760 s` 两次
系统回拨，实测 `map -> odom` 最长发布间隔为 `0.051 s`，无 TF 外推报错。
机器人完成两段预建图及避障目标，但保守净空仅 `0.112 m`，局部绕行偏移
`0.707 m`，碰撞监视器介入 1 次，三项安全判据未通过。
在同一世界把障碍横移 `3.0 m` 后，机器人到达目标，绕行偏移为 `0.041 m`，
两张代价地图的观测检查及绕行检查按预期失败，launch 非零退出。该次在仿真运行
期间也跨过两次系统回拨，无 TF 未来外推报错。

修复版在历史验收世界 `slam_world` 跨过两次运行期回拨（`1.673 s`、`1.716 s`），
TF 最长发布间隔为 `0.051 s`，组合端到端回归通过。机器人在障碍注入阶段耗时
`15.2 s`，保守净空 `0.207 m`，局部绕行偏移 `1.123 m`，局部和全局代价地图标记
时延分别为 `0.216 s` 和 `1.480 s`，零恢复、零碰撞监视器介入。

同一个评分器在自研 3D 链路的 `slam_world.sdf` 正向复跑通过。采用仿真真值后，
保守车体净空为 `0.324 m`，障碍附近绕行偏移为 `1.154 m`，局部和全局代价地图
标记时延分别为 `0.568 s` 和 `1.432 s`，碰撞监视器介入次数为 0。
将同一障碍横移 `3.0 m` 后，绕行偏移降至 `0.229 m`，`detour_observed`
及两项局部感知检查均失败，launch 非零退出。

2026-12-08 在 `structured_loop_3d` 用单调时钟补丁和原安全门限复测，复现
同样三项失败：到达目标，但净空 `0.118 m`、绕行偏移 `0.688 m`、监视器介入一次。
仿真时间线上，障碍生成后 `0.140 s` 触发 `FootprintApproach`，`0.588/0.652 s`
时局部/全局代价地图首次**发布**含障碍的栅格，`0.928 s` 时观测到首条绕行
全局路径。最低净空出现在转向绕行前，不能把发布延迟等同于代价地图内部首次
更新延迟，也不能将介入解释为物理碰撞。

同日仅将评分器的 `monitor_state_topic` 改到空话题，保留实际监视器与控制链，
回归在导航前以 `COLLISION_MONITOR_UNAVAILABLE` 和 `VERDICT FAIL` 非零退出。
监视器接通、箱体横移 `3.0 m` 的对照中，机器人到达目标，最大绕行偏移
`0.013 m`；两张代价地图未观测到障碍，`detour_observed` 按预期失败。
新增判据后，`slam_world` 正样本仍通过：局部/全局标记时延 `0.600/1.760 s`，
净空 `0.234 m`、绕行 `1.139 m`，零恢复、零监视器介入。

#### 结构化走廊：障碍注入时机 A/B

保持箱体中心 `(3.40, 0.35)`、目标 `(6, 0)`、预建图路线、Nav2 参数和评分门限
不变。使用组合安全回归入口、`world_file:=structured_loop_3d.sdf`、
`startup_delay:=5.0`、`activation_timeout:=65.0` 和每趟独立的数据库；加载单调
时钟 overlay。依次运行 `dynamic_spawn_station:=0.70`、`auto`、`0.70`。

| 触发 x (m) | 净空 (m) | 绕行偏移 (m) | 监视器介入 | 局部入图计时 (s) | 结果 |
| ---: | ---: | ---: | ---: | ---: | --- |
| 0.70 | 0.313 | 0.728 | 0 | 2.184 | 局部时延、绕行判据失败 |
| 2.25（默认） | 0.156 | 0.699 | 1 | 0.420 | 绕行、介入判据失败 |
| 0.70 | 0.300 | 0.724 | 0 | 2.220 | 局部时延、绕行判据失败 |

两次默认时机（含上面的 `0.118 m` 样本）均在绕开之前达到最近点，
监视器在箱体生成后 `0.072–0.140 s` 介入，第一条绕行全局路径在
`0.716–0.928 s` 后才被观测到。提前注入两次均无介入，保守净空均超过
`0.15 m`，支持“发现突发障碍时已缺乏完成重规划并开始绕行的空间”，
而不是“绕行路径必然不安全”。这些时间戳不能进一步区分地图内部更新、
规划调度和控制响应各占多少。

提前注入留下两项彼此独立的评分问题。局部地图宽 `3 m`，启动注入时箱体
中心距车约 `2.6 m`，在滚动窗之外，计时包含等待障碍进窗的行驶时间。
绕行偏移阈值则把两外接圆半径之和直接当成距名义路线的必要偏移；实际箱体
中心偏路线约 `0.35 m`，向南侧避让时，距箱体与距路线是不同的量。
这些历史样本仍按当时的评分记录，没有追认 PASS。

2026-12-10 修复两个评分量：局部时延在有窗外证据时从首次采到入窗起算；
绕行使用第一次越过箱体站位时的横向间隔。保留 `0.15 m` 净空、
`0.760 m` 横向间隔、零监视器介入及至多三次恢复的门限。

默认注入位置 `x=2.25 m` 未变。单降 MPPI 前进上限从 `0.50` 到
`0.25 m/s` 能保住净空、消除监视器介入，但按新版判据的两趟只有一趟通过，
另一趟触发五次恢复。再把全局代价地图更新和单目标重规划从 `1` 提到
`4 Hz` 后，一趟在生成后 `0.332 s` 就收到绕行路径，但两趟仍各触发五次
恢复。真值轨迹与 `Failed to make progress` 日志把这个残余问题定位在
急转绕行的路径跟踪阶段，非障碍未入图。未修改进度检查器或恢复预算。

保持低速与快速重规划，换用 Jazzy 标准 Regulated Pure Pursuit（`0.45 m`
前视、保留碰撞预测和监视器），只作为 RGB-D 组合入口默认值。三次在原注入
位置均 PASS，净空 `0.264/0.291/0.259 m`，横截面间隔
`1.076/1.076/1.071 m`，耗时 `26.7/26.5/28.0 s`，均零恢复、零介入。

`0.25 m/s` 下的移障反例按预期失败（偏移 `0.046 m`，障碍不遮挡名义路线）；
提前注入通过，局部首次采到入窗时已标记，完整生成至标记时延仍为 `4.996 s`。
同档在 `slam_world` 的净空只有 `0.132 m`，因此不能直接采用为共享默认速度。
最终用 `0.20 m/s` 复测，走廊一趟净空 `0.297 m`，`slam_world` 两趟
分别为 `0.193/0.177 m`，三趟均通过，零恢复、零监视器介入。
这些结果仅覆盖本仿真场景，不等于任意近距离或任意速度下都无需安全介入。

## 启动与故障注入验收

十个复合 3D launch 入口均有无界面冒烟检查，验证作用域、关键节点持续在线、
异常栈和子进程死亡。Nav2 启动期 configured 未 activate、以及运行期先接受目标
再失活的两种故障注入，均要求提前退出并归类为 `INFRA_UNSTABLE`；未知故障代码
不得被当作基础设施噪声放过。

2026-12-05 补测了导航回归的动作服务依赖。测试进程报告 `bt_navigator` 为 active
但不提供动作服务，导航回归以 `NAV2_GOAL_RESPONSE_TIMEOUT`、`INFRA_UNSTABLE`
和退出码 2 在墙钟 `2.20 s` 内结束。RGB-D 固定回放传入不存在的 bag，launch
返回非零。固定回放和在线回归的失败回调也通过了启动短命子进程的测试。

两条注入的结果 JSON 为
[启动期](results/2026-08-12-nav2-fault-injection-startup.json)（`nav2_startup_timeout`，
墙钟 `46.3 s` / 预算 `300 s`）与
[运行期](results/2026-08-12-nav2-fault-injection-runtime.json)（`nav2_runtime_lost`，
墙钟 `68.8 s` / 预算 `300 s`），两者的 `fault_class` 均为 `dependency_lost`。

这两条注入验证了“探索器诊断 → 回归 verdict → campaign 汇总”整条归因链，而非
只验证各层单元测试。完整步骤和结果见[工程事件](incidents.md#nav2-依赖失活不能被解释为地图完成)。
