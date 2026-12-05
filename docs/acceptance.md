# 验收记录

本页回答“每条链路凭什么算通过”。启动命令与操作流程见各工作流；性能数值见
[性能与标定](performance.md)，故障归因见[工程事件](incidents.md)。原始逐日表格和
所有历史上下文仍保留在[性能历史档案](archive/performance-chronicle.md)。

## 验收原则

- 验收输入、评分与真值独立于待测估计链路；真值仅用于离线评分。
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

两次短程活动冒烟使用官方 `rtabmap_sync/rgbd_sync`、外部轮速 + IMU `/odom` 和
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
