# ly_sensing：激光雷达局部三维感知

`ly_sensing` 从 ROG-Map 的 ROS 1 核心迁移而来。它接收**已配准的激光雷达点云**与**跟踪参考帧的里程计位姿**，维护局部三维占据图和障碍物膨胀图，可选输出 frontier、ESDF 和局部 2.5D 地形。ROS 节点使用上游 TF 转换输入和输出，但不发布 TF 或里程计，不做点云配准、去畸变或导航规划。统一 launch 根据配置选择普通建图或动态节点；动态功能可在包内加载全局 PCD，输出三维先验差分与二维增量占据图，详见 [动态障碍方案与实施记录](docs/dynamic_obstacles.md)。

## 1. 构建与启动

本包可独立克隆到任意 ROS 工作区的 `src/perception`，无需下载 planner 或完整 ly_sensing 工作区，也不需要相邻的 ROG-Map 源码。目标为 Ubuntu 22.04、ROS 2 Humble；需要已有 `colcon`、`rosdep` 及本包依赖。开发约束见 [AGENTS.md](AGENTS.md)。

首次独立获取：

```bash
mkdir -p ~/perception_ws/src
cd ~/perception_ws/src
git clone https://github.com/yesHuang1037/perception.git
cd ..
```

以下命令在包含 `src/perception` 的工作区根目录执行；完整工作区中也使用相同隔离目录。依赖缺失时按需使用 `rosdep install --from-paths src/perception --ignore-src --rosdistro humble -r -y`，先确认不会改变其他正在使用的包的共享依赖。

```bash
source /opt/ros/humble/setup.bash
CMAKE_BUILD_PARALLEL_LEVEL=2 colcon --log-base log/perception build \
  --base-paths src/perception --packages-select ly_sensing \
  --build-base build/perception --install-base install/perception \
  --symlink-install --executor sequential \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF
source install/perception/local_setup.bash
ros2 launch ly_sensing ly_sensing.launch.py
```

`--base-paths src/perception` 只发现感知包，构建和安装不会覆盖 planner。示例关闭测试；测试方法见第 5 节。没有雷达也能启动；节点会报告正在等待的两个话题，不会在首次有效输入前发布地图。新终端检查前加载 Humble 和 `install/perception/local_setup.bash`。

独立开发后在 perception 仓库内提交并推送 `origin/main`；完整工作区通过 submodule 固定引用某个已发布提交，验证后再在主仓库提交新版引用。两个远端需要依次推送，不会自动同步。完整命令见工作区的 [双仓库使用说明](https://github.com/guizipiaoxue/ly_sensing/blob/master/SUBMODULES.md)。

### 统一入口与功能开关

统一使用 `ros2 launch ly_sensing ly_sensing.launch.py`，修改对应配置文件后重启：

| 功能开关 | 配置文件 | 作用 |
|---|---|---|
| `dynamic.enabled` | `config/dynamic_obstacles.yaml` | 功能总开关；当前为 `false`，关闭时启动普通 ROG-Map 节点，开启时启动内含 ROG-Map 的动态障碍节点 |
| `terrain.enabled` | `config/terrain.yaml` | 当前为 `true`；开启时额外启动独立地形节点，关闭时不创建该进程 |

两个开关可任意组合。始终只运行一个建图实例，地形直接读取上游云，与动态功能独立。
`dynamic.enabled` 是 launch 的进程选择开关；`dynamic.difference_enabled` 继续只控制动态节点内部的先验差分，
关闭差分仍保留动态节点、状态门控与二维增量图接口，不能代替功能总开关。
不提供运行时切换；通过 `ros2 param set` 不能启停进程。
旧 `dynamic_obstacles.launch.py` 仅作为同一统一入口的别名保留，同样遵守两个开关，**不再强制开启动态功能**。
不要同时启动两个入口。组合与回归结果见 [统一启动验证记录](docs/unified_launch_validation.md)。

### 动态障碍配置

先在 `config/dynamic_obstacles.yaml` 或其外部副本中设置 `dynamic.enabled: true`，并填写 `z_min_offset_m` 和 `z_max_offset_m`。
`dynamic.difference_enabled` 核心默认 true，当前随包 YAML 为 false；开启时还需配置 `dynamic.prior_pcd` 全局 PCD，
支持绝对路径及 launch 解析的 `package://包名/相对路径`；关闭时不解析或加载先验。核心未配置的两个高度偏移为 `.nan`，
随包 YAML 已提供数值示例，使用前须按实际安装高度检查；无有效配置会以 ERROR 停止启动。
它们是相对 IMU 全局 Z 的 map-Z 偏移，允许负数，不是离地高度。

```bash
ros2 launch ly_sensing ly_sensing.launch.py dynamic_config:=/absolute/path/to/dynamic.yaml
```

路径可为绝对路径或 `package://包名/相对路径`；launch 将 URI 解析为已安装资源的绝对路径。
仅通过文件配置路径和高度；launch 不再提供 `prior_pcd`、`z_min_offset`、`z_max_offset` 参数。
动态节点加载 input → mapping → visualization → dynamic 四份参数文件；独立地形节点另加载 input 和 terrain，均可用对应的
`*_config` 参数替换。动态文件只保存新增参数，不重复覆盖建图与可视化参数。
输入为定位输出的 map 系完整配准云、map 系 IMU 三维里程计和可信定位状态。
处理顺序为原 ROG-Map → 原始占据空间降噪 → 障碍判定（当前为可选全局先验差分）→ DBSCAN 密度过滤 →
随 IMU 高度移动的高度带及二维投影 → 八邻域投影面积过滤 → 一次 3×3 方形核闭运算
（先膨胀后腐蚀，只并回面积过滤后保留的种子）。

建图继承 mapping 的 5 cm、抽样步长 **2**、逐帧批次 **1** 和 fading **5 秒**；本入口不暗中调参。
二维 XY 全长读取 `visualization.range` 的 XY，默认 6×6 m、5 cm、120×120；Z 分量不控制高度带。
二维图每轮重建，无额外二维历史。`difference_distance_m` 默认 0.10 m，稳定体素中心到最近
先验点距离严格大于该阈值才作为新增障碍，包括新增后静止的物体。
关闭差分后继续建图及空间过滤，结构云保留，障碍云为空，有效输入成功处理后的二维图全部为 free。
体素柱分类尚未实现；核心已分开空间过滤、差分判定和二维投影，供后续接入。

**差分后密度与投影面积过滤：** 核心默认开启两层过滤；当前随包 YAML 两者均关闭，以文件中的实际值为准，可分别启停，修改后重启生效。

| 参数（均在 `dynamic` 下） | 默认值 | 判定与单位 |
|---|---|---|
| `density_filter_enabled` | `true` | 在先验差分后启用 DBSCAN 密度过滤 |
| `density_radius_m` | `0.15` | 三维闭球邻域半径，m |
| `density_min_points` | `6` | 核心点最少邻域体素数，包含自身 |
| `area_filter_enabled` | `true` | 二维投影后、闭运算前启用面积过滤 |
| `min_projected_area_m2` | `0.02` | 八邻域连通区域最小保留面积，m²；等于阈值保留 |

密度在差分体素中心上统计，不是原始雷达回波密度，不使用已匹配先验的静态点补足邻居数。
保留全部 DBSCAN 密度簇的核心点及边界点，删除噪声，保持输入顺序；没有额外的最小簇大小条件。
原 `min_cluster_voxels` 仍只用于差分前的 26 邻域连通簇过滤，与差分后的密度阈值独立。
密度过滤使用全高度差分体素，随后才按原 Z 高度带投影。

面积使用高度带及 XY 输出范围内实际占据格数乘以 `grid_resolution_m²`，不是包围盒、凸包或三维点数。
同一 XY 格中的多个高度体素只计一格；默认 5 cm 栅格下，`0.02 m²` 为 8 格。
小区域先删除再执行闭运算，避免噪声先被连接扩大；面积过滤不改变三维障碍云。
全部过滤或空输入时，二维图仍按当前增量层语义输出全 `0`，不增加多帧确认或二维历史。

半径和面积须为有限正数，半径平方须有限，邻域点数须为正整数；即使关闭过滤也校验参数，非法配置启动报错。
调参时保持同一录包、地图分辨率和 Z 配置，分别观察结构云、障碍云和二维图：增大半径或降低最少邻居数通常会保留更多点，
增大最小投影面积会删除更多小区域。默认阈值只是起点，尚未经过实测标定；细杆、低矮小物体也可能被滤除。
连续、密集且面积较大的地面波动仍可能通过，本功能不做地面估计。
两个开关均设为 `false` 时恢复原有差分及投影处理。

`dynamic.publish_debug_topics: false` 时仅创建 `~/dynamic/grid` 业务发布器；随包 YAML 当前为 `true`，还会创建
`~/dynamic/structured_cloud`、`~/dynamic/obstacle_cloud` 和 `~/dynamic/status`；开关只读，修改后重启。
调试关闭时跳过点云转换和状态序列化，但仍订阅 `dynamic.state_topic`，用于可信度和版本门控。
所有动态输出为 Reliable / Volatile / Keep Last 1，原三维入口不受开关影响。

| 输出话题 | 显示内容与具体作用 |
|---|---|
| `~/dynamic/grid` | 二维新增障碍增量图：`100` 为新增障碍及闭运算补出的障碍，其他格默认 `0`，不输出 `-1`。用于观察所选高度带内新增障碍的 XY 分布；RViz 使用 Map 显示。 |
| `~/dynamic/structured_cloud` | 原始占据层经过 26 邻域小簇过滤后的体素中心，包含静态结构和新增障碍。用于检查建图及空间降噪效果；RViz 使用 PointCloud2 显示。 |
| `~/dynamic/obstacle_cloud` | 到先验最近点距离超过阈值、且经过 DBSCAN 密度过滤的全高度差分体素。用于检查密度过滤后的新增障碍，包括新增后静止的物体；关闭差分时为空。RViz 使用 PointCloud2 显示。 |
| `~/dynamic/status` | 文本状态：结果有效性、最近结果时间、处理代次和内部状态原因。用于判断暂停、恢复及结果新鲜度；通过 `ros2 topic echo` 查看，不显示几何内容。 |

两份调试点云都保留局部地图的全高度，尚未执行二维高度带筛选、面积过滤或形态学处理，
因此高处差分点或投影面积不足的密集小簇可能出现在障碍云中而不出现在二维图中。
二维图每轮从全 `0` 重建，障碍覆盖为 `100`，无二维历史。
`0` 表示本增量层未标记障碍，包括没有回波的区域，不表示已观测或保证可通行；
不能代替静态 `/map`，也不改变原三维地图的未知语义。地形独立运行，是否启动由 `terrain.enabled` 决定。

在 `config/visualization.yaml` 或其外部副本中修改以下参数即可更改最终输出话题，重启生效：

```yaml
visualization:
  topics:
    dynamic_grid: "~/dynamic/grid" # 可改为 /local_costmap
    dynamic_structured_cloud: "~/dynamic/structured_cloud"
    dynamic_obstacle_cloud: "~/dynamic/obstacle_cloud"
    dynamic_status: "~/dynamic/status"
```

支持绝对、相对和 `~` 私有名称，正常 ROS remap 仍生效；话题名须合法非空，
启用输出解析后不得重名。修改话题名不改变消息内容、坐标系或 QoS。

动态入口只展示本功能的输入／门控、先验、差分、投影和发布配置，青色模块标题、绿色初始化通过。
初始化完成和首帧发布分别只提示一次。
通过实例级开关关闭 ROG-Map 的常规配置、初始化和清图打印，原三维入口保持现状。
不再输出动态 WARN；点云／位姿断流、版本或时钟变化仍按原规则保护和清历史，终端保持静默。
首次定位初始化静默等待；明确 LOST，或曾获得可信定位后失信、缺地图、状态断流时输出 ERROR。
必要参数、先验、状态解析、关键输入校验和算法失败保留 ERROR，每类错误在一次异常周期内只报一次。
仅此前出现 ERROR 且新栅格实际成功发布后输出一次绿色恢复信息，包含错误、代次及结果时间；
正常连续帧和仅发生静默事件后的恢复不打印日志，不新增配对／出图停滞告警或超时参数。
三路接收超时默认各 1 秒（单调墙钟），不同于 50 ms 配对间隔和 5 秒建图 fading。
失效停止发图、清在线历史，不伪造新鲜空图。调试关闭时消费者必须检查图时间戳；
需要显式 valid/generation 通知时开启调试输出。ROS 自身 `/rosout`、参数事件和服务保留。

沿用 IMU 统一射线起点的近似，未修正真实雷达偏移和扫描内逐点原点。
完整新增参数、输入/输出、状态原因、恢复条件、限制及验证记录见
[docs/dynamic_obstacles.md](docs/dynamic_obstacles.md)。

## 2. 接入现有雷达和里程计

1. **点云：** 上游先完成配准、融合及必要的去畸变，然后用 `PointCloud2.header.frame_id` 如实标注 XYZ 所在的参考帧。节点按点云时间把 XYZ 转到建图系。要求 `float32 x/y/z`；启用强度过滤时还要求 `float32 intensity`。非有限点会被丢弃。
2. **里程计：** `Odometry.header.frame_id` 是位姿的参考系，`child_frame_id` 是这份位姿描述的跟踪帧（如车体或 IMU）。节点按里程计时间将这份位姿转到建图系，供滑窗和 ESDF 使用。`input.odom_child_frame` 必须和消息的子帧一致。裸节点的回退值 `base_link` 只是示例；安装 `input.yaml` 使用 `imu`。原三维入口不要求特定层级。`input.cloud_topic`、`input.odom_topic` 填实际上游话题，例如 `/cloud_registered`、`/lidar_slam/odom`。
3. **射线：** 单雷达开启射线时，填写 `input.lidar_frame`。节点从 TF 查询 `odom_child_frame ← lidar_frame`，和消息位姿组合，得到真正发出激光的原点。不需要另发一条 `odom → lidar` 的里程计话题。如果原有里程计消息已经给出雷达位姿，两项都填同一个雷达帧即可。只改消息里的名字不会旋转或平移位姿；用车体原点代替雷达可能在错误的路径上清空体素。
4. **时间：** 两个消息时间戳必须有效、非零、使用同一时钟基准；`ApproximateTime` 默认接受不超过 **50 ms** 的间隔。节点不插值里程计消息，也不退回最新里程计或最新 TF。输入所需 TF 在对应时间不可用时会跳过该配对，并限频告警。

### 两种接入方式

| 用途 | `mapping.yaml` | `visualization.yaml` | 所需 TF |
|---|---|---|---|
| 先联调局部地图 | `map.integration_frame: odom` | `visualization.output_frame: ""` | 输入帧需要在对应时间可转换到 `odom`；已经在 `odom` 的输入无需查 TF。若只验落点，可设 `map.raycasting.enabled: false`，无需车体到雷达的 TF。 |
| 和先验图对齐显示 | 仍设 `map.integration_frame: odom` | `visualization.output_frame: map` | 在上行所需 TF 之外，需有输出时间对应的 `map ← odom`，允许经过中间帧。也可把 `map` 换成任意可达的目标帧。 |

例如，先验图定义 `map`，重定位节点发布 `map → odom`；里程计和外参发布者负责其余 TF。`ly_sensing` 不要求 `odom` 下的机器人帧怎么命名、经过几级。现场尚无外参或双雷达已经融合为一个配准点云时，先关闭射线，只融合有效落点，既不沿途清空也不初始化雷达近场；输入的帧、时间戳、里程计子帧及必要的输入 TF 仍会验证。**共同坐标系不等于共同的发射原点**，本包不实现双雷达逐点多原点射线。

旧配置升级：删除 `input.map_frame`（存在时节点会报错退出），按上表分别设置 `map.integration_frame` 与 `visualization.output_frame`。保留上游消息的真实帧名，不要为了匹配配置而改 `header.frame_id`。

可以直接加载编辑后的源码配置，无需每次重编译：

```bash
ros2 launch ly_sensing ly_sensing.launch.py \
  input_config:="$(pwd)/src/perception/config/input.yaml" \
  mapping_config:="$(pwd)/src/perception/config/mapping.yaml" \
  terrain_config:="$(pwd)/src/perception/config/terrain.yaml" \
  visualization_config:="$(pwd)/src/perception/config/visualization.yaml"
```

任何未指定的配置使用安装目录里的默认文件。参数在启动时读取，修改后重启节点。使用外部 `/clock` 时可设置 `use_sim_time:=true`；这不改变按输入消息时间戳配对的规则。

## 3. 原三维入口 ROS 话题

下表输入为安装 YAML 默认值；直接运行裸节点时仍使用 `~/input/cloud`、`~/input/odom` 回退值。动态入口话题另见上文说明。

| 方向 | 默认话题 | 类型 | 说明 |
|---|---|---|---|
| 输入 | `/ly_localization/registered_cloud` | `sensor_msgs/msg/PointCloud2` | 已配准激光雷达点云 |
| 输入 | `/ly_localization/odometry` | `nav_msgs/msg/Odometry` | 两帧由消息标注；位姿表示跟踪帧在里程计参考帧中的位置和朝向 |
| 输出 | `/ly_sensing/map/occ` | `sensor_msgs/msg/PointCloud2` | 概率图的占据体素中心 |
| 输出 | `/ly_sensing/map/inf_occ` | `sensor_msgs/msg/PointCloud2` | 障碍物膨胀体素中心 |
| 可选 | `/ly_sensing/map/unk` | `sensor_msgs/msg/PointCloud2` | `visualization.publish_unknown` 开启时发布 |
| 可选 | `/ly_sensing/map/inf_unk` | `sensor_msgs/msg/PointCloud2` | 还需开启 `map.inflation.unknown_enabled` |
| 可选 | `/ly_sensing/map/frontier` | `sensor_msgs/msg/PointCloud2` | 开启 `map.frontier.enabled` 时发布探索边界 |
| 可选 | `/ly_sensing/map/esdf`、`/ly_sensing/map/esdf/neg` | `sensor_msgs/msg/PointCloud2` | 开启 `map.esdf.enabled` 时发布建图系的水平切片，随后变换到输出帧；`intensity` 为着色值 |
| 输出 | `/ly_sensing/map/map_bound` | `visualization_msgs/msg/MarkerArray` | 局部窗（橙）、显示盒（紫）、最近更新候选范围（绿）、可选 ESDF 范围（蓝），附白色英文语义文字 |
| 可选 | `/ly_sensing/terrain/surfaces` | `sensor_msgs/msg/PointCloud2` | 地形候选分类云，可单独关闭调试发布 |
| 可选 | `/ly_sensing/terrain/grid` | `sensor_msgs/msg/PointCloud2` | `terrain.enabled` 开启时由独立地形节点发布，见下文 |

默认输入是 **Best Effort / Volatile**，`~/map/*` 输出是 **Reliable / Volatile**。关闭 `visualization.enabled` 时不创建 `~/map/*` 发布器，底层更新照常。`~/map/*` 时间戳取**最近一次提交批次的点云时间**。一轮输出共用该时刻的同一个 TF，转换各层点坐标和边框顶点，而不只是改标签。输出 TF 缺失时不等待，跳过本轮发布、下轮重试，不影响建图。没有新提交时，不用最新重定位变换重投影旧快照。收到重复输出不代表地图仍然新鲜，应检查时间戳。

`map_bound` 中边框的含义及参数对应如下。`size` / `update_box` / 显示 `range` 的三个数均为
建图系 XYZ 方向全长（m），实际范围可能经过栅格对齐和裁剪。

| 颜色 | 白色文字 | 物理语义与参数 |
|---|---|---|
| 橙 | `Local map window` | `map.size` 对应的局部地图窗口，窗口内仍可能未知；滑动模式下随跟踪位置移动 |
| 紫 | `Visualization region` | 跟踪位置 ± `visualization.range / 2`，裁剪到局部地图及 `map.virtual_height_range`，仅限制显示查询 |
| 绿 | `Update candidate bounds` | 最近批次原点及处理后端点形成的候选包围盒；不代表盒内全部体素已更新，也不等于 `map.raycasting.update_box` |
| 蓝 | `ESDF updated region` | `map.esdf.update_box` 经栅格对齐和地图边界裁剪后的有效计算范围，仅启用 ESDF 且有有效区域时显示 |

`map.raycasting.update_box` 限制雷达附近的射线更新长方体，`map.raycasting.range` 则是
`[沿射线清空起始距离, 最大射线长度]`，二者目前没有单独的 Marker。绿色候选包围盒随实际输入变化。

白色文字为朝向相机的 `TEXT_VIEW_FACING` Marker，高度 `0.22 m`，锚点位于各框不同顶角上方
`0.2 m`（偏移在建图系计算）。文字与框使用同一输出 TF、frame 和时间戳，位于原有的 MarkerArray
话题，无需新增订阅。边框 namespace 为 `ly_sensing_bounds`，文字为 `ly_sensing_bounds_labels`，
对应 ID 均为紫 `0`、橙 `1`、绿 `2`、蓝 `3`；ESDF 区域失效时同时删除蓝框和对应文字。

## 4. 模块与参数

```text
已配准 PointCloud2 ─┐
                     ├─ 时间配对与输入 TF → LySensing / ProbMap → 输出 TF 与地图话题
跟踪帧 Odometry ────┘                          ├─ SlidingMap：维护窗口与索引
                                                ├─ RayCaster：遍历射线，生成 hit/miss
                                                ├─ InfMap / CounterMap：粗格汇总和增量膨胀
                                                ├─ FreeCntMap：可选 frontier 的邻域计数
                                                └─ ESDFMap：可选的局部有符号距离场
```

- `input.yaml`：输入话题、里程计子帧、射线原点帧、TF 查询等待和时间同步。输入参考帧从消息读取。
- `mapping.yaml`：建图坐标系、局部窗口、点过滤、射线、概率模型及可选层。`map.size` 是沿建图系 XYZ 轴的全长，不是全局地图范围。滑动模式下窗口跟随跟踪位置并按体素对齐，固定模式以 `map.sliding.fixed_origin` 为中心。跟踪位置出窗时，滑动模式先移动窗口，下一组有效输入才继续融合；固定模式拒绝窗外位姿。
- **更新范围：** `map.raycasting.update_box` 是以雷达原点所在体素为中心、裁剪到局部地图的 XYZ 全长，用来限制射线更新；`map.esdf.update_box` 是以跟踪位置所在格为中心的距离场更新范围。frontier 根据更新后已知空闲格的邻域计算，没有独立的更新盒参数。Marker 中绿色盒是批次更新候选范围，不是 YAML 里的射线配置盒。
- `visualization.yaml`：输出坐标系、话题、发布频率、显示盒和 ESDF 高度切片。显示范围在建图系内裁剪，输出变换不会改变它，也不会修改、重采样或清除体素。

**地图语义：** 未知不是空闲，窗口外不是已经观测过的安全区，滑出窗口的数据也不是全局历史。障碍膨胀层没有障碍时，仍可能落在原始概率图未知区。frontier 只是未知和已知自由空间的边界，不会产生探索目标。需要完整地图语义的进程应使用 C++ 查询，而不是解读 RViz 点云。

**障碍 fading（安装 YAML 默认开启，裸配置默认关闭）：** 在 `mapping.yaml` 里设置 `map.fading.enabled: true`，并按需调整
`map.fading.timeout_sec`（默认 `5.0` 秒，须为有限正数）。最后一次命中批次提交后，窗口内仍占据的体素
到期回到未知（不是已知空闲）。只暂存或未提交的命中、射线穿过都不续期；已经滑出窗口的体素直接丢弃。
fading 不区分静态和动态障碍，遮挡或断流期间，两者都可能过期。它独立于 raycasting 开关和可视化：
节点使用自身时钟每 100 ms 检查一次，仿真时钟暂停时不老化。可视化仍采用最近提交的点云时间戳和对应 TF。

### 独立的上游点云地形分析

`terrain_analysis_node` 直接订阅 `input.yaml` 指定的上游已配准点云和里程计，只加载输入及
`config/terrain.yaml`。统一 launch 仅在 `terrain.enabled: true` 时启动该独立进程，提供 `terrain_config` 参数。
也可单独运行（将文件路径替换为安装目录或实际配置）：

```bash
ros2 run ly_sensing terrain_analysis_node --ros-args \
  --params-file src/perception/config/input.yaml \
  --params-file src/perception/config/terrain.yaml
```

地形不读取 ROG-MAP 的结构化点云、概率快照、膨胀、射线、fading 或动态差分输出，也不依赖地图提交。
输入话题以当前 `input.yaml` 为准；DLIO 的 `deskewed` 和定位模块的 `registered_cloud` 都必须实际满足
已配准、消息坐标系和时间戳约定。“原始”表示本包收到的上游 XYZ，保留上游已有的去畸变。
不使用地图的抽样、强度过滤或体素中心替换；雷达射线外参缺失不会阻塞地形，输入点坐标和里程计 TF 仍须有效。

流程为：逐帧按自身时间戳转换到 `terrain.integration_frame` → 最近 N 帧真实坐标累积 →
按 XY 格与高度带提取多层候选 → 有界确定性 RANSAC 与内点重拟合 → 当前支撑层选择 →
四邻域生长、平面区域划分及边界台阶。历史点保持固定分析系坐标，不按最新车体位姿重复变换。
空帧也推动 N 帧窗口退出；首帧即可分析，不必等窗口满。缺 TF、非法时间戳或无效位姿不进入窗口。
没有新帧时不生成新结果，ROS 时钟跳变也不会单独触发地形。超过总点数上限时拒绝整帧并报告错误，不截断。

XY 支撑列仅用于去重和计数，不构造占据体素或替换点坐标。候选按实际点高度分组，局部拟合每个
支撑列最多贡献一个内点，须有足够多不同列、非共线二维分布以及候选自身的支持。
种子仅从实际候选中选择，参考高度为 `tracking.z - tracking_height_m`，依次按高度误差、水平距离、
固定格序打破平局。缺测格不补地面，BFS 不跨缺测格或超过连接高差的边界。
区域生长同时检查邻接法向、边界高差和区域起始平面残差，避免逐格漂移。

纯点云没有“已知空闲”信息，因此移除下方空闲探测，**不再确认悬空表面**。
`below_free_ratio` 保留字段但为 NaN；类别 2 保留数值但不产生。
盖板仍可成为其他几何表面，机器人到达上层后可选择该层；不能据此宣称它被识别为悬空盖板。
`thickness_m` 是该候选观测点的最大与最小 Z 之差，不是实体厚度，也不是连续占据段厚度。
地面标签只表示当前支撑层的几何归属，不代表可通行性或承载能力；不接入动态二维投影或 planner。

参数统一位于 `terrain.*`，修改后重启。旧 `map.terrain.*` 明确报迁移错误，需移到独立配置并去掉 `map.`。
`below_probe_depth_m` 和旧的下方空闲比例参数已移除，不能继续填写。
核心和裸节点默认关闭地形；当前本地 YAML 保留开启。跟踪高度 `0.0` 是原有配置的迁移值，仍须核对实际跟踪原点高度，不能视为已完成标定。

| 参数 | 核心／节点默认值 | 含义 |
|---|---|---|
| `integration_frame` | `map` | 固定分析系，Z 向上，与重力对齐；独立于建图系配置 |
| `size_xy` | `[6.0, 6.0]` | 分析区 XY 全长，m |
| `resolution_m` | `0.20`，当前 YAML `0.10` | 地形格尺寸，须为支撑列分辨率至少两倍的整数倍 |
| `support_resolution_m` | `0.05` | XY 支撑列尺寸，m，不影响真实 XYZ |
| `tracking_height_m` | `-1` 未配置，当前 YAML `0.0` | 跟踪帧原点实际离地高度，m；开启时必须非负 |
| `accumulation_frames` | `5` | 最近有效帧数，正整数，空帧计数 |
| `max_accumulated_points` | `1000000` | 全部保留帧的总点数上限，包含分析范围外点；正整数，最大一亿 |
| `cluster_band_m` | `0.04` | 同一地形格内原始点候选的高度带宽，m |
| `fit_tolerance_m` | `0.04` | 法向距离、同平面边界高差及区域残差容差，m |
| `fit_radius_m` | `0.30` | 局部拟合水平半径，m |
| `min_fit_columns` | `6`，当前 YAML `3` | 最少不同 XY 支撑列数，至少 3 |
| `fit_max_hypotheses` | `128` | 每候选拟合假设次数上限，1 至 100000 |
| `max_surface_slope_deg` | `60` | 地面候选几何坡度上限，小于 90°，并非底盘限制 |
| `normal_angle_deg` | `15` | 同平面生长法向差上限，(0,90]° |
| `seed_radius_m` / `seed_tolerance_m` | `0.75` / `0.15` | 种子搜索半径／高度容差，m |
| `max_connection_height_m` | `0.35` | 支撑层共享边界最大连接高差，m |
| `min_step_height_m` | `0.08` | 最小台阶高差，m，不超过连接高差 |
| `publish_debug_surfaces` | `true` | 是否发布候选，不影响 grid 分析 |
| `max_result_age_sec` | `0.5` | 从累积点快照复制前到发布的最大年龄，steady clock 秒 |

所有几何距离须有限且为正，跟踪高度须非负；参数集中校验，非法值启动报错。
分析网格及拟合边缘最多 100000 格。只复制当前分析区及拟合边缘内的真实点，Z 不受地图虚拟边界裁剪。
单后台线程执行拟合和 BFS，待处理任务与完成结果各只保留最新一份。
普通新帧、渐进移动不取消在途结果；输入时间戳回退或跟踪位置离开上一分析窗口时清空累积并硬失效旧任务。
按任务序号递增发布，保留快照的真实输入时间戳、跟踪位置和网格坐标；结果可以早于最新输入。
年龄包含快照复制、排队、计算、消息转换及等待发布，与 ROS 时钟、点云时间的绝对值无关。
超龄丢弃，不伪造新时间戳或新空图，最多每 5 秒报告一次原因、年龄和计算耗时。
20 ms 定时器只领取完成结果；开启 DEBUG 日志可查看实际发布年龄和分析耗时。

`/ly_sensing/terrain/grid` 保留 **24 字节点布局**、组织方式和 **Best Effort / Volatile / Keep Last 1** QoS。
不受显示开关或输出 TF 影响，使用独立分析系及累积窗口最新帧的点云时间戳（可能早于最新输入）。
网格坐标与跟踪位置同样来自原快照，不使用最新位姿重标记；下游若做 TF 转换应查询该时间戳。X 索引变化最快，尺寸取覆盖分析范围所需的格数。

| 字段 | 类型 / 偏移 | 含义 |
|---|---|---|
| `x`, `y` | float32 / 0,4 | XY 格中心，未知格也保留 |
| `z`, `slope_deg` | float32 / 8,12 | 地面高程和局部坡度，无效时 NaN |
| `step_height_m` | float32 / 16 | 最大绝对边界台阶；有比较但低于阈值为 0，无可靠边界为 NaN |
| `ground_valid`, `step_valid` | uint8 / 20,21 | 各自有效标记；不代表四边都已观测或可通行 |

`/ly_sensing/terrain/surfaces` 为非组织 PointCloud2，同样 Best Effort / Volatile / Keep Last 1，每候选一个点，
仅含实际分析区，不含拟合边缘。布局为 56 字节，尾部 3 字节填零：

| 字段 | 类型 / 偏移 | 含义 |
|---|---|---|
| `x,y,z` | float32 / 0,4,8 | 候选观测中心，m |
| `normal_x,normal_y,normal_z` | float32 / 12,16,20 | 向上单位法向，无效时 NaN |
| `slope_deg`, `thickness_m` | float32 / 24,28 | 坡度和候选观测点的竖直跨度 |
| `fit_residual_m`, `below_free_ratio` | float32 / 32,36 | 法向距离 RMS；下方空闲比例固定 NaN（无证据） |
| `support_columns`, `fit_columns` | uint32 / 40,44 | 候选自身不同原始列数 / 拟合内点不同原始列数 |
| `region_id` | uint32 / 48 | 当前地面的本轮平面区域编号，0 表示未分配，跨轮不追踪 |
| `classification` | uint8 / 52 | 0 未知、1 当前地面、2 保留不产生、3 其他拟合表面 |

先核对跟踪帧原点的实际离地高度，再结合上游真实回波覆盖调整累积帧数、拟合半径和最少支撑列数。
累积过多会增加运动物体残影；半径过大可能混合台阶和曲面，容差过宽可能接纳波动。
完全没有地面回波时，即使附近障碍点很多，仍不能推出地面。
合成回归只验证算法和时序契约，真实效果需另用冻结稀疏录包验证。
本次构建与数值结果见[原始点云验证记录](docs/terrain_raw_cloud_validation.md)；
[概率图验证记录](docs/terrain_probability_validation.md)仅记录被替换实现的历史结果。

### C++ 复用

下游 CMake 使用 `find_package(ly_sensing REQUIRED)` 和 `target_link_libraries(your_target PRIVATE ly_sensing::core)`。头文件为 `<ly_sensing/ly_sensing.hpp>`。在 ROS 包的 `package.xml` 中还应声明 `<depend>ly_sensing</depend>`。

- `ly_sensing::LySensing(map_config)` 由调用方传入核心参数。`updateMap(cloud, tracking_position, ray_origin)` 的参数都使用建图系，单位为米；开启射线时须传入雷达原点，关闭时可传 `std::nullopt`，不清空近场。旧 `updateMap(cloud, lidar_pose)` 保持用雷达位置做跟踪和射线，并保留旧近场初始化行为。更新返回 `Committed`、`Buffered`、`WindowShifted` 或 `Rejected`。
- C++ 调用方开启 `MapConfig::fading_en` 后，须串行定期调用 `expireObstacles()` 驱动过期，返回本次清除的占据体素数。默认使用 `steady_clock`；也可用 `LySensing(map_config, clock)` 注入纳秒时钟，未就绪时返回 `std::nullopt`。
- 可用 `insideLocalMap`、`getGridType` 和 `getInfGridType` 查询；先判范围，再按 `OCCUPIED`、`KNOWN_FREE`、`UNKNOWN` 解释结果。`boxSearch` 输出占据、未知或 frontier 的体素中心，`boxSearchInflate` 查询膨胀图的占据和启用后的未知层。`isLineFree` 默认不通过未知区，且始终拒绝窗口外线段。
- `esdf()` 关闭时返回 `nullptr`。启用时先看 `hasUpdatedRegion()` 和 `getUpdatedBbox()`；`getDistance` 返回米，更新范围外返回 NaN。梯度插值还需相邻格在更新区内。同一对象的更新和查询由调用方串行执行。
- 独立地形链接 `ly_sensing::terrain`，使用 `<ly_sensing/terrain.hpp>` 的
  `TerrainAnalyzer(TerrainConfig)::analyze(TerrainSnapshot, tracking_position)`，输入 `TerrainPoints`
  为原始 XYZ 的 `std::vector<Eigen::Vector3d>`，不依赖 ROG-MAP 或 ROS。
  `<ly_sensing/terrain_accumulator.hpp>` 提供最近 N 帧的 `TerrainAccumulator`，调用方串行添加与复制。
  `TerrainResult{grid, surfaces}` 保持地形输出结构；`TerrainGrid` 使用左下角原点及 `cells[y * width + x]`。
  地图的四状态快照接口仍可独立使用，但不再作为地形输入。

## 5. 自检与排查

```bash
ros2 node info /ly_sensing
ros2 param get /ly_sensing map.integration_frame
ros2 param get /ly_sensing visualization.output_frame
ros2 topic info -v /ly_sensing/input/cloud
ros2 topic info -v /ly_sensing/input/odom
# 接入真实数据后查看首个已提交地图的元信息（用 Ctrl-C 退出持续查询）
ros2 topic echo /ly_sensing/map/occ --field header
```

- **节点存在但没有地图：** 检查话题、QoS、两路时间戳和 `child_frame_id`。日志中 `Ignoring input pair` 说明该对输入未融合；检查提示中的源帧、目标帧和时间。`Skipping output` 则表示该轮 TF 投影未发布，可先把输出帧留空确认局部建图。
- **RViz 看不到：** 先把 `Fixed Frame` 设为输出 `header.frame_id`（安装配置为 `map`），加入 `/ly_sensing/map/occ`、`/ly_sensing/map/inf_occ` 以及 `/ly_sensing/map/map_bound`。查看 ESDF 时用 `Intensity` 着色，并确保切片高度在 ESDF 更新盒内。
- **障碍被误清空或整体偏移：** 核对点坐标所属帧、里程计的跟踪原点、到实际雷达的外参及输入时间戳。只改帧名或加大同步阈值解决不了错误外参或时钟偏差。

安装 `package.xml` 中的测试依赖，并用上述隔离构建命令开启 `-DBUILD_TESTING=ON` 后，运行合成数据和核心回归测试：

```bash
colcon --log-base log/perception test \
  --base-paths src/perception --packages-select ly_sensing \
  --build-base build/perception --install-base install/perception
colcon test-result --test-result-base build/perception --verbose
```

本目录迁移基线为相邻 `ROG-Map/rog_map` 工作树（本地 `df59c21` 及当时已存在的本地改动）。保留了迁移文件中的上游声明，许可文本见 `licenses/`。原始 ROS 1 文件和示例不属于本包。
