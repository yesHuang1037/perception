# 动态障碍提取：设计、配置及实施记录

本功能位于现有 `ly_sensing` 包，执行文件 `dynamic_obstacles_node`，统一入口
`ly_sensing.launch.py`；设置 `dynamic.enabled: true` 启用，旧动态 launch 是同一入口的别名。
不修改上游定位或 planner，不自动接入规划。
这里的“动态”指先验之外的新增占据，也包括新增后静止的物体，不估计速度。

## 处理链与边界

```mermaid
flowchart LR
    C[完整 map 系配准云] --> G[原有 ROG-Map]
    O[map 系 IMU 三维里程计] --> G
    S[定位状态门控] --> G
    G --> V[原始占据体素中心]
    V --> N[26 邻域连通簇过滤]
    N --> B{差分开关}
    P[开启时加载全局 PCD 只读 KD-tree] --> D[三维单向差分]
    B -->|开启| D
    B -->|关闭| E[无障碍判定: 空障碍云及全 free 栅格]
    D --> H[随 IMU 高度平移的 map-Z 高度带]
    H --> X[XY 投影与一次闭运算]
```

完整点云先进入唯一在线地图，不先做高度裁剪、不用差分点云更新第二张地图。
原有概率、命中优先、射线遍历、滑窗、膨胀及 ESDF 算法保持原样。
`occupiedCenters()` 查询完整局部窗口的原始占据层，包含窗口边缘、排除虚拟地面和顶面，
不使用膨胀层。26 邻域包括共面、共边、共顶点，按不同体素计数，初始删除少于 3 个体素的簇。
空间稳定不等于跨帧确认；不要求物体连续出现多帧。

差分开启时在启动阶段显式加载全局 PCD，仅需 scalar float32/float64 XYZ（内部转换为 float32，超出可表示范围则拒绝），可有额外字段。
文件必须非空、全部 XYZ 有限；坏文件直接停止启动。
全局地图资源、坐标和版本必须与定位一致，运行中不更新先验，也不自动从定位读取其地图。
`dynamic.difference_enabled` 默认为 true。开启时对每个稳定中心查询最近先验点，
距离 **严格大于** `difference_distance_m` 才视为新增障碍。
关闭时不解析先验路径、不加载 PCD，也不构建或查询 KD-tree，先验参数可省略；
继续空间过滤和建图，结构云保留，障碍云为空，有效提交后的二维图全为 `0`。
体素柱特征分类尚未实现，不把关闭差分解释为已启用其他分类器。

核心数据流为 `occupiedCenters → filterStructure → classifyByPrior → projectObstacles`，
ROS 层负责输入校验、先验加载、门控和发布。空间过滤结果独立于差分开关；
后续体素柱分类可使用稳定结构并将占据种子交给二维后处理，本轮不新增插件接口。
公共核心调用改为 `process(occupied, tracking)`，不再传入仅供旧零值证据使用的 observed 点云。
该差分不表示先验中的物体已消失，也不证明检测物体正在运动。

## 输入与射线约定

| 输入 | 约定 |
|---|---|
| `/ly_localization/registered_cloud` | 已去畸变、已配准，XYZ 在 `map`；扫描末时间；非零有效时间戳 |
| `/ly_localization/odometry` | `header.frame_id=map`，`child_frame_id=imu`；三维 IMU 全局位姿 |
| `/ly_localization/state` | `std_msgs/String`，可解析对象，包含 `trusted`、`has_map`、`stamp_ns` 及下述四个版本字段；可选 `state`、`reason` 辅助错误说明 |

新入口明确要求 `map.integration_frame=map`、`input.odom_child_frame=imu`、
`input.lidar_frame=imu`，并拒绝其他配置。上游输入已经在建图系，输入转换是单位变换，
无需 TF；不把 `/pose_2d` 当作高度来源，也不把 `/ly_lio/odometry` 当全局位姿。
原有三维入口的通用消息时刻 TF 功能保持原样。新入口保留 ApproximateTime 与
`input.sync_max_delay_sec=0.05`；不插值、不使用最新位姿或最新 TF 补齐缺失数据。

**本轮沿用原功能的统一 IMU 射线起点。** 开启射线时将里程计位置同时传给 tracking_position 和
ray_origin；关闭射线时仍沿用原入口的空 ray_origin。没有新增外参参数、没有给已配准点云额外平移，也没有通过外参把 IMU 原点换成
真实雷达原点。物理雷达与 IMU 的位置偏移、扫描内运动造成的逐点原点差异均暂未修改。
这是用户选择保留的单原点近似，不能称为精确射线、逐点射线或完成精确射线验证。

点云和里程计订阅为 SensorDataQoS，适配 Best Effort 或 Reliable 上游。
状态订阅为 Reliable / Volatile / Keep Last 1；重复的正常状态可保持状态心跳。
相同云或里程计时间戳会被丢弃，不能用冻结位姿维持建图或刷新位姿新鲜度。

## 高度带：具体压缩哪些三维点

只有已经通过三维差分的体素才可能标记二维障碍，采用用户选择的
**随机器人高度移动**方式，沿全局 map 的 Z 轴定义：

\[
[z_{imu}^{map}+\Delta z_{min},\ z_{imu}^{map}+\Delta z_{max}]
\]

体素中心为 z、边长 r 时，体素高度区间 `[z-r/2,z+r/2]` 与上述闭区间相交即保留。
上下边界相切也算相交。高度带随 IMU 升降平移，不随横滚或俯仰旋转。
map 的 XY 平面是全局坐标基准；本方案不拟合地面、不查询先验地面，也不将机器人脚下地面
假定为 z=0。`z_min_offset_m`、`z_max_offset_m` 是相对 IMU 全局 Z 的偏移，不是离地高度。

两个偏移必须在 YAML 中显式配置（默认 `.nan`，未填写以 ERROR 退出），有限且下限小于上限，允许为负。程序不根据 IMU 离地高度
或伸缩机构状态推算高度带；车高从约 0.24 m 变化到 0.3～0.4 m 的碰撞范围需要配置者覆盖。
若要按伸缩状态动态切换，本轮尚未提供运行时参数更新。
例如 **仅在已测量确认适用时**，`-0.20/+0.30 m` 表示从 IMU 下方 20 cm 到上方 30 cm，
不表示离地 0～0.50 m。

`structured_cloud` 包含全高度稳定占据结构；`obstacle_cloud` 包含全高度差分结果。
只有二维 grid 执行高度带筛选，便于检查高处障碍为何未投影。

## 二维图与值语义

map 系 XY 全长直接读取 `visualization.range` 的 X/Y，默认 6×6 m、分辨率 0.05 m、120×120 格。
没有独立二维尺寸 ROS 参数；旧 `dynamic.size_x_m/size_y_m` 被显式拒绝。
范围除以二维分辨率须为整数，最多 400 万格；Z 分量只属于原可视化，不参与投影高度筛选。
新入口不启动原三维显示适配器，`visualization.enabled` 不关闭动态 grid。
下左角为 `floor((imu_xy-size_xy/2)/resolution)*resolution`，原点 Z=0、yaw=0。
原点随网格对齐移动，机器人相对图中心最多有一格的对齐偏移。
行主序索引 `y*width+x`；窗口外不输出、不视为安全。

每轮从全 `0` 重新生成，无二维历史，不产生 `-1`。差分体素中心按 XY 落格；默认做一次 3×3 闭运算，
先膨胀再腐蚀（OpenCV `MORPH_CLOSE`、3×3 全 1 方形核、一次迭代、常量零边界），
再与原始障碍种子取并集，防止边缘种子被侵蚀。闭运算连接小间隙、填小孔，不等于安全膨胀。
只实现可关闭的闭运算；开运算、二维小簇删除、额外安全膨胀均未启用或新增。

| 数值 | 含义 |
|---|---|
| 100 | 本轮高度带内新增占据，或闭运算补出的障碍，覆盖默认空闲值 |
| 0 | 本增量层未标记障碍，包括无回波、被过滤的小簇、先验匹配或高度带外等区域 |

`0` 不要求本帧回波支持，也不代表已观测、射线证实的空闲或机器人完整轮廓可通行。
差分为空仍发布当前结构、空障碍云和全 `0` 栅格；关闭差分时同样输出全 `0`，
但保留定位门控，输入无效不能发布伪造的新鲜空闲图。
本图是动态增量层，不能直接替代静态 `/map`；三维概率地图仍区分未知、空闲和占据。

## 状态、线程与失效

唯一后台线程串行拥有地图：更新、过期、占据查询、差分与投影均在该线程执行。
回调只校验、配对并提交容量为 1 的待处理槽，积压时覆盖为最新配对；不会创建无界任务队列。

建图要求 `trusted=true && has_map=true`、时间戳有效且不为明确 `LOST`。
首次合法初始化状态可为零时间戳，但不会接纳建图；其余有效输入要求正时间戳。四字段
`runtime_generation/epoch/state_generation/pose_revision` 任意变化，或发布者 GID 改变、
状态无法解析、定位失信、消息时间回退、节点 ROS 时钟回退，都会增加本地 generation、
清空待处理任务并作废旧结果；工作线程在下一次调度释放旧在线地图。
每轮发布前在锁内再次检查 generation 和新鲜度，避免在途旧计算复活。
同步队列按 generation 重建，恢复后必须重新接收可信状态和新的一对云/位姿。

单调墙钟 watchdog 默认检查 1 s 静默：状态、有效且时间前进的位姿或配准云任一超时即失效。
三维过期仍沿用原 fading 算法，使用节点 ROS 时钟，默认 5 s（继承 mapping）；仿真时 ROS 时钟暂停会暂停
地图过期，但墙钟断流判定继续运行。新图只在新提交后发布，不通过定时重发伪造新图。
处理错误或非法输入输出 invalid，不刷新旧结果的 source_stamp；恢复需要新可信状态和输入。

状态、云和位姿**没有共同快照身份**。门控、GID、版本检查和 50 ms 配对无法严格证明三者
属于同一定位版本；状态交界处仍可能漏过或保守丢弃输入。先验文件版本也无法通过这些话题
自动核对。本轮不声称提供原子快照或严格同版本保证。

## 启动、配置来源与发布

先执行包 README 的隔离构建并加载 `install/perception/local_setup.bash`。
需要 OpenCV core/imgproc、PCL io/kdtree 和 yaml-cpp；依赖均只链接本包目标。
先编辑 `config/dynamic_obstacles.yaml` 的外部副本，填入两项高度偏移；开启差分时填先验路径，示意：

```yaml
/**:
  ros__parameters:
    dynamic:
      difference_enabled: true
      prior_pcd: "/absolute/path/to/global_prior.pcd"
      z_min_offset_m: -0.20  # 仅示意，必须按实际避碰范围替换
      z_max_offset_m: 0.30
```

可在完整默认动态文件副本中修改这些字段，保留其余新增参数，再启动：

```bash
ros2 launch ly_sensing ly_sensing.launch.py dynamic_config:=/absolute/path/to/dynamic.yaml
```

launch 只组织文件和进程，不再提供 `prior_pcd`、`z_min_offset`、`z_max_offset` 参数。
支持 `input_config`、`mapping_config`、`visualization_config`、`dynamic_config`、`terrain_config` 和 `use_sim_time`。
`dynamic.enabled` 选择普通建图或含建图的动态节点；`terrain.enabled` 独立决定是否启动地形节点，修改后重启。
默认加载顺序 input → mapping → visualization → dynamic；dynamic 文件不包含 map 或
visualization 的重复配置。保留 `package://包名/相对路径` 写法，仅在差分开启时解析；
关闭时资源包或 PCD 不存在也不影响启动。所有功能参数只读，修改后重启；非法配置、PCD 校验失败以 ERROR
退出，修正并重启后才重新校验，不宣称启动失败能自动恢复。
不要同时用默认同名 `ly_sensing` 节点启动两个入口；独立调试须使用不同命名空间/名字。
统一 launch 不重复启动 ROG-Map；地形使用独立上游点云处理链路，配置见 `terrain.yaml`。

| 配置来源 | 动态入口实际读取的值 |
|---|---|
| `mapping.yaml` | 概率体素 0.05 m、point_stride **2**、batch_size **1**、fading 开启且 **5.0 s**；地形单独读取 `terrain.yaml`；其余射线/概率/膨胀/ESDF/滑窗值原样读取 |
| `visualization.yaml` | `visualization.range` XY 全长用于二维尺寸，默认 `[6,6,4]` 得到 120×120；Z 不作高度带；`visualization.topics.dynamic_*` 设置输出名称，原显示适配器不启动 |
| `input.yaml` | 输入话题、map/imu 约定、50 ms 配对间隔和队列等 |
| `dynamic_obstacles.yaml` | 仅下表新增参数，不再强制 stride=1 或覆盖 fading=0.5 s |

本入口要求 `batch_size=1`、terrain 关闭、建图系 map、跟踪/射线帧 imu；不满足时明确报错，
不静默覆盖。调整抽样或 fading 只修改 mapping 文件。

| 新增只读参数（`dynamic.` 前缀） | 默认值 | 含义与校验 |
|---|---|---|
| `state_topic` | `/ly_localization/state` | 定位可信度、地图存在性、代次和版本门控；始终订阅，不受调试开关影响，非空 |
| `difference_enabled` | `true` | 是否执行先验差分；false 时无障碍判定，二维全 free，保留建图、空间过滤及定位门控 |
| `prior_pcd` | `""` | 差分开启时必填绝对路径（launch 也支持 package://包名/相对路径），XYZ 有限非空、与定位同坐标及版本；关闭时不解析或加载 |
| `z_min_offset_m` | `.nan` | 必填 map-Z 下偏移（m），有限，允许负数 |
| `z_max_offset_m` | `.nan` | 必填 map-Z 上偏移（m），有限且大于下偏移 |
| `difference_distance_m` | `0.10` | 稳定中心到最近先验点距离严格大于阈值时为新增障碍，开启差分时须为有限正数，m |
| `min_cluster_voxels` | `3` | 26 邻域簇最少不同体素数，整数 ≥1 |
| `grid_resolution_m` | `0.05` | 二维格边长，有限正数，m；XY 尺寸来自 visualization 文件 |
| `closing_enabled` | `true` | 一次 3×3 方形核闭运算后并回种子 |
| `input_timeout_sec` | `1.0` | 云/有效前进位姿/可解析状态分别按接收单调墙钟检查，有限 `(0,60]` s |
| `publish_debug_topics` | `false` | 只控制三项调试输出的创建与转换/序列化，不改变算法和内部有效性门控 |

输出名称单独配置在 `visualization.yaml`，均为只读参数：

```yaml
visualization:
  topics:
    dynamic_grid: "~/dynamic/grid" # 例如改为 /local_costmap，最终发布名随之改变
    dynamic_structured_cloud: "~/dynamic/structured_cloud"
    dynamic_obstacle_cloud: "~/dynamic/obstacle_cloud"
    dynamic_status: "~/dynamic/status"
```

名称支持绝对、相对和私有形式，ROS remap 继续生效；启动校验名称合法且非空，
启用输出的最终名称（含 remap）不得重复。调试开关只控制调试发布器，不改变配置后的 grid 名称。

| 输出（默认节点名 `/ly_sensing`） | 类型 | 默认 | 开启调试 | 显示内容与具体作用 |
|---|---|---|---|---|
| `~/dynamic/grid` | OccupancyGrid | 发布 | 发布 | 所选高度带内新增障碍的二维 XY 分布，含闭运算结果；用于观察动态增量层。 |
| `~/dynamic/structured_cloud` | PointCloud2 | 不创建发布器 | 发布 | 原始占据层经过 26 邻域小簇过滤后的体素中心，包含静态结构和新增障碍；用于检查占据结构及降噪效果。 |
| `~/dynamic/obstacle_cloud` | PointCloud2 | 不创建发布器 | 发布 | 稳定中心到先验最近点距离严格超过差分阈值的三维点；用于检查差分是否误检或漏检，不表示已估计目标运动速度；关闭差分时为空。 |
| `~/dynamic/status` | String | 不创建发布器 | 发布 | valid/source_stamp_ns/generation/reason 文本；用于判断当前结果是否有效、何时产生，以及暂停或等待的原因。 |

### 显示与排查方式

`~` 是节点私有命名空间。默认节点 `/ly_sensing` 的二维话题展开为
`/ly_sensing/dynamic/grid`，其余话题同理；修改节点名或命名空间后随之变化。
RViz 的 Fixed Frame 设为 `map`，添加 Map 查看 grid，添加 PointCloud2 查看两份调试点云。
采用 RViz 的 Map 配色方案时，通常 `100` 为黑色、`0` 为白色、`-1` 为灰色；
当前增量图不再生成 `-1`，有效图未标障碍处通常显示白色。配色由显示端决定，实际语义以栅格数值为准。点云颜色也由 PointCloud2 显示设置决定，
不通过点云颜色区分静态或运动状态。

- **grid**：每轮将所有格设为 `0`；高度带内新增障碍及闭运算补出的格置 `100`。
  无回波、先验匹配或无有效障碍投影的区域仍为 `0`，不表达观测覆盖范围。
  不累计二维历史；三维历史障碍被清除且未再次判定占据后，原位置回到 `0`。
  关闭差分时全 free 只表示当前未启用障碍判定，不能作为安全通行证据。
- **structured_cloud**：显示当前局部地图内、排除虚拟地面及顶面边界的稳定占据体素中心，
  不是原始雷达回波，也不是全局先验点云。三维地图短时保留的历史占据也可能出现在其中。
- **obstacle_cloud**：开启差分时是 structured_cloud 中不匹配先验的点，包含新增后静止的物体；关闭时为空。
  两份点云均保留局部地图全高度，不受二维投影高度带限制，也没有二维闭运算补点。
  因此高处差分点可以只出现在障碍云中；二维闭运算补出的格也可能没有对应障碍云点。
- **status**：不显示几何内容，可用 `ros2 topic echo /ly_sensing/dynamic/status` 查看。
  `valid` 表示内部结果有效性；`source_stamp_ns` 是最近成功发布结果的云时间，
  `generation` 用于区分处理代次，`reason` 说明正常、等待或保护失效的内部原因。
  它反映的是动态功能状态，与订阅的上游定位 state 话题不是同一个输出。

所有动态输出为 Reliable / Volatile / Keep Last 1，几何数据共享本轮云时间及 map 系。
调试关闭时不做两份点云消息转换或状态序列化。status 开启后约 10 Hz 心跳，
`source_stamp_ns` 仅在成功提交并发布后前进，invalid 时保留最近提交时间，启动前为 0。
失效停止发布 grid 和两份点云，不更新旧图时间、不撤回已送达图；RViz 可能继续保留最后一帧，
画面仍在不代表功能正在持续更新。status 开启时继续反映内部失效状态。默认消费者须检查 grid 时间戳；
需要显式 valid/generation 通知时开启调试输出。ROS `/rosout`、参数事件和服务保留，
本开关不影响原三维入口的发布器。

## 终端参数、异常与恢复

动态入口只输出本功能的配置，模块为 `[Dynamic/Input]`、`Prior`、`Difference`、
`Projection`、`Publication`：输入/状态话题与三路超时、先验加载或跳过状态、差分开关、过滤与差分参数、
高度带公式/二维范围/分辨率/行列/默认值 0/闭运算、实际启用的话题/调试开关/QoS。
不打印建图参数摘要，不打印 ROG-Map 的常规配置、初始化成功和清图信息。
地图配置的 C++ `routine_output_enabled` 默认为 true，仅动态入口设为 false，按实例传递至
概率、膨胀、计数、ESDF 和 frontier 层（含 ESDF 常规耗时打印）；原三维入口保持输出，不重定向 stdout/stderr，
不影响原有异常检查和算法。此开关不新增为 ROS/YAML 参数。

青色模块标题使用 ANSI `\033[1;36m`；初始化通过、首帧发布及错误恢复使用绿色
`\033[1;32m`，每条末尾 `\033[0m` 复位。初始化和首帧各一次，正常连续运行静默。
ROS 自身基础设施及第三方库的真实错误输出不通过全局重定向隐藏。

| reason 或异常键 | 终端输出 | 处理与恢复条件 |
|---|---|---|
| `waiting_for_localization` / `waiting_for_fresh_pair` | 静默 | 首次等待可信状态和新云/位姿；启动提示中说明等待，不重复日志 |
| `localization_lost` | ERROR | 上游可选 `state=LOST`，即使首次定位前也报错；暂停、作废旧结果并清历史 |
| `localization_untrusted` | 曾获得可信状态后为 ERROR；首次初始化静默 | trusted=false、has_map=false 或初始化零时间戳；清历史，重新等待可信状态和新配对 |
| `localization_state_timeout` | ERROR | 曾获得可信状态后，状态接收静默超过 input_timeout_sec；即使因其他输入已暂停也检查，清历史并等待恢复 |
| `input_timeout` | 静默 | 点云或有效前进位姿断流；原有保护继续执行，状态断流另按上项报错 |
| `publisher_restart` | 静默 | GID 改变，作废旧任务并清历史，重新等待有效输入 |
| `localization_version_changed` | 静默 | 四字段版本变化，清历史，使用新状态及新配对 |
| `input_time_rollback` / `state_time_rollback` / `clock_time_rollback` | 静默 | 时间回退，作废旧结果并清历史，重新等待有效输入 |
| `waiting_for_map_commit` | 静默 | 窗口重定位尚未提交，暂停输出并保留移动后的地图，下次提交后继续 |
| `invalid_localization_state` | ERROR | 必需字段缺失、解析错误、负时间戳、非初始化状态非法零时间戳等 |
| `invalid_input_header/cloud`、`invalid_input_header/odometry` | ERROR | 输入 frame 或消息时间戳不合法 |
| `invalid_odometry` / `invalid_cloud` | ERROR | 位姿或点云关键校验失败 |
| `processing_error` | ERROR | 地图拒绝或算法抛异常，清历史，新有效输入处理成功后继续 |
| 启动参数/PCD 校验失败 | ERROR | 停止启动，修正配置后重启，不输出运行恢复提示 |

上游可选 `state`、`reason` 按已发布字段读取；不要求旧发布端新增字段，缺少时仍按可信度和
历史可信状态判断。首次等待时允许 `trusted=false`、`stamp_ns=0` 且 state 为空或 INITIALIZING，
但不接受这类状态驱动建图。明确 LOST 即使 trusted 字段矛盾地为 true 也不能驱动建图。

撤销动态节点所有 WARN，不把原 WARN 批量提升为 ERROR；门控、新鲜度、清历史和在途结果
作废逻辑保持有效。没有新增配对或结果停滞告警，不新增进度超时参数。
内部保护原因与终端错误记录分开；开启调试时 status 仍报告内部 valid/generation/reason。
同类 ERROR 从首次出现到新结果成功发布前只打印一次，详情变化只更新记录，
不每 5 秒提醒；不同错误类型仍各自首次报告。单项校验或输入恢复时不打印绿色提示。
只有此前出现过 ERROR 且新一轮地图实际提交并发布后，才统一输出一次绿色
“二维占据栅格输出已恢复”，包含错误类型及最新详情、当前代次和此次结果时间戳，
随后清除本周期去重记录。仅发生静默事件时恢复也静默；恢复后同类错误再发生可重新报告。

三种时间限制不同：50 ms 限制云/位姿的消息时刻间隔；1 s 分别检查三路输入的有效接收静默
（冻结位姿/重复云不刷新，可信状态允许相同时间戳心跳）；5 s 是原三维障碍 fading，
不等于输入超时或二维保留时间。没有额外配对结果超时参数。

## 已知检测限制与验证记录

先验覆盖不全、建图密度差异、定位误差或姿态误差会造成误检；贴近先验表面
（阈值内）的新增物体可能漏检；小于连通簇阈值的真实目标可能被过滤。
短时保留会造成最多约 fading 时间的残留，射线清空也可能提前清除，不能宣称严格 5 s 保留。
图的 6×6 m 范围不等于全范围都有传感器观测。扫描末单 IMU 原点近似可能错误清空；本轮未修正。

当前测试源码：`test_dynamic_obstacles.cpp` 覆盖静态/新增/噪声/小簇、重复体素、空差分、
默认空闲、无二维历史、关闭差分无先验、负偏移、升降、闭区间边界、二维索引、形态学及原始层过期。
`test_dynamic_pipeline.py` 使用独立命名空间合成数据，覆盖输出契约、俯仰横滚不旋转高度带、
冻结位姿、定位失信、版本切换、断流、时间回退、坏状态、发布者重启及门控后无旧结果发布。
`test_dynamic_defaults.py` 使用安装目录的 input/mapping/visualization 配置与文件配置的高度，
验证继承 stride=2/fading=5 s、原射线和 ESDF、非方形范围跟随、调试开关前后图一致，
自定义话题结果一致，以及关闭调试仍保留门控；ROS 测试使用 float64 和 float32 XYZ 先验。
`test_dynamic_disabled_pipeline.py` 通过实际 launch 入口复用整套门控契约，确认关闭差分时
不存在的先验资源包不影响启动，障碍云为空、二维图全 free。
`test_dynamic_config.py` 验证未配置高度、缺失/错误 PCD、旧尺寸参数及非整数格数以 ERROR 退出，
并覆盖空/非法话题及最终名称冲突（包括 ROS remap 后冲突）。
ROS 管线还检查首次初始化静默、明确 LOST、运行后失信/状态断流、ERROR 周期内去重、
原 WARN 场景静默、绿色复位、仅实际出图后统一恢复、窗口重定位先暂停再提交的行为。
核心测试检查实例级常规输出开关不影响更新，且原入口默认输出仍保留。日志断言读取实际终端输出，保留原始 ANSI 复位序列。
门控边界测试检查失效后无旧发布，不声称覆盖所有线程调度排列。

| 验证项目 | 当前记录 |
|---|---|
| Release 隔离编译 | 2026-12-10 通过；Humble / GCC 11.4.0，限制并行度 2 |
| 新核心与 ROS 合成测试 | 2026-12-10 通过；动态核心 11 个用例及 4 个动态 ROS 测试目标；ROS_DOMAIN_ID=184，ROS_LOCALHOST_ONLY=1 |
| 原地图、TF、fading、地形回归 | 2026-12-10 全部通过；全包 12 个 CTest 目标通过，colcon 汇总 55 项、0 错误/失败/跳过 |
| 相同输入与冻结参数的真实回放 | 未执行；需记录数据版本、配置、误检、漏检、拖影、端到端延迟 |
| 全局先验版本与实机运行配置核对 | 未执行；启动前由部署者核对 |
| 性能与资源测量 | 未执行；完整窗口遍历和全局 KD-tree 尚无性能承诺 |
| 硬件实测 | 未执行 |
| 精确射线与逐点原点验证 | 未执行；相关改进明确延后 |

验证命令（工作区根目录、独立终端）：

```bash
source /opt/ros/humble/setup.bash
CMAKE_BUILD_PARALLEL_LEVEL=2 colcon --log-base log/perception build \
  --base-paths src/perception --packages-select ly_sensing \
  --build-base build/perception --install-base install/perception \
  --symlink-install --executor sequential \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON
ROS_DOMAIN_ID=184 ROS_LOCALHOST_ONLY=1 ROS_LOG_DIR=/tmp/ly-perception-regression \
  colcon --log-base log/perception test \
  --base-paths src/perception --packages-select ly_sensing \
  --build-base build/perception --install-base install/perception \
  --event-handlers console_direct+ --ctest-args --output-on-failure
colcon --log-base log/perception test-result --test-result-base build/perception --verbose
```

本轮保留上游头文件已有 unused 参数/函数告警，没有全局压制。
初轮沙箱运行出现 DDS 接口/套接字权限错误，未作为最终通信验收；
最终回归在允许本机 DDS 通信的独立 domain 184 中完成。
构建遇到沙箱环境探测停滞后终止该次任务，在相同隔离范围、并行度 2 下重新构建通过。
初次构建修正了 Humble message_filters 同步回调绑定兼容性；后续隔离构建通过。
本机 Fast DDS 的端点查询将 depth 报为 0（未指定），因此 ROS 测试核对可靠性和持久性，
Keep Last 1 由发布器显式构造，不使用端点 depth=0 推断实际历史深度。
构建/测试没有修改 planner 的源码、依赖、构建目录、安装环境或运行实例；
未额外执行 planner 独立运行验收，未做动态增量层到 planner 的自动接入。

2026-12-09 日志调整记录：动态入口关闭地图实例常规打印；启动仅展示动态配置；
撤销 WARN；关键 ERROR 按异常周期去重；运行后失信/缺地图/状态断流和明确 LOST 报错；
仅成功出图后统一绿色恢复。保留用户已有 YAML 路径、高度等设置，测试使用独立临时参数文件。
非法配置测试通过 keep_alive 保持测试生命周期，避免预期退出被误判为测试提前结束；
首帧发布提示单独计数，即使首帧前发生 ERROR 也恰好提示一次。

2026-12-10 差分与二维接口调整：新增默认开启的 difference_enabled；关闭后保留结构过滤，
先验资源不解析、不加载；二维每轮默认 0，仅障碍为 100。输出话题改为 visualization 文件配置，
支持相对/绝对/私有名称和 remap，并检查启用输出名称冲突。
体素柱分类尚未实现；核心移除 observed 参数，分开过滤、分类及投影。
本轮 Release 隔离构建通过；12 个 CTest 目标通过（60.34 s），colcon 汇总 55 项、零错误/失败/跳过。
涵盖关闭差分时缺失先验资源包的实际 launch、自定义三种形式输出名称的结果一致、
非法/重复话题及 remap 冲突，以及两种差分状态下相同的定位门控和失效恢复契约。
首次回归的开启分支测试入口签名不符合 launch_testing 约定，改为无参入口后全包回归通过。
保留当前 YAML 中的 package:// 路径、高度和调试开关；未修改 planner。
真实回放、性能测量及硬件实测未执行。
