# ly_sensing：激光雷达局部三维感知

`ly_sensing` 从 ROG-Map 的 ROS 1 核心迁移而来。它接收**已配准的激光雷达点云**与**跟踪参考帧的里程计位姿**，维护局部三维占据图和障碍物膨胀图，可选输出 frontier、ESDF 和局部 2.5D 地形。ROS 节点使用上游 TF 转换输入和输出，但不发布 TF 或里程计，不做点云配准、去畸变、二维占据投影、导航规划或先验图加载。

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

## 2. 接入现有雷达和里程计

1. **点云：** 上游先完成配准、融合及必要的去畸变，然后用 `PointCloud2.header.frame_id` 如实标注 XYZ 所在的参考帧。节点按点云时间把 XYZ 转到建图系。要求 `float32 x/y/z`；启用强度过滤时还要求 `float32 intensity`。非有限点会被丢弃。
2. **里程计：** `Odometry.header.frame_id` 是位姿的参考系，`child_frame_id` 是这份位姿描述的跟踪帧（如车体或 IMU）。节点按里程计时间将这份位姿转到建图系，供滑窗和 ESDF 使用。`input.odom_child_frame` 必须和消息的子帧一致。默认的 `base_link` 只是示例，不要求任何特定的层级。`input.cloud_topic`、`input.odom_topic` 填实际上游话题，例如 `/cloud_registered`、`/lidar_slam/odom`。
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
  visualization_config:="$(pwd)/src/perception/config/visualization.yaml"
```

任何未指定的配置使用安装目录里的默认文件。参数在启动时读取，修改后重启节点。使用外部 `/clock` 时可设置 `use_sim_time:=true`；这不改变按输入消息时间戳配对的规则。

## 3. ROS 话题

| 方向 | 默认话题 | 类型 | 说明 |
|---|---|---|---|
| 输入 | `/ly_sensing/input/cloud` | `sensor_msgs/msg/PointCloud2` | 已配准激光雷达点云 |
| 输入 | `/ly_sensing/input/odom` | `nav_msgs/msg/Odometry` | 两帧由消息标注；位姿表示跟踪帧在里程计参考帧中的位置和朝向 |
| 输出 | `/ly_sensing/map/occ` | `sensor_msgs/msg/PointCloud2` | 概率图的占据体素中心 |
| 输出 | `/ly_sensing/map/inf_occ` | `sensor_msgs/msg/PointCloud2` | 障碍物膨胀体素中心 |
| 可选 | `/ly_sensing/map/unk` | `sensor_msgs/msg/PointCloud2` | `visualization.publish_unknown` 开启时发布 |
| 可选 | `/ly_sensing/map/inf_unk` | `sensor_msgs/msg/PointCloud2` | 还需开启 `map.inflation.unknown_enabled` |
| 可选 | `/ly_sensing/map/frontier` | `sensor_msgs/msg/PointCloud2` | 开启 `map.frontier.enabled` 时发布探索边界 |
| 可选 | `/ly_sensing/map/esdf`、`/ly_sensing/map/esdf/neg` | `sensor_msgs/msg/PointCloud2` | 开启 `map.esdf.enabled` 时发布建图系的水平切片，随后变换到输出帧；`intensity` 为着色值 |
| 输出 | `/ly_sensing/map/map_bound` | `visualization_msgs/msg/MarkerArray` | 局部窗（橙）、显示盒（紫）、最近更新候选范围（绿）、可选 ESDF 范围（蓝），附白色英文语义文字 |
| 可选 | `/ly_sensing/terrain/grid` | `sensor_msgs/msg/PointCloud2` | `map.terrain.enabled` 开启时发布，见下文 |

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

**障碍 fading（默认关闭）：** 在 `mapping.yaml` 里设置 `map.fading.enabled: true`，并按需调整
`map.fading.timeout_sec`（默认 `5.0` 秒，须为有限正数）。最后一次命中批次提交后，窗口内仍占据的体素
到期回到未知（不是已知空闲）。只暂存或未提交的命中、射线穿过都不续期；已经滑出窗口的体素直接丢弃。
fading 不区分静态和动态障碍，遮挡或断流期间，两者都可能过期。它独立于 raycasting 开关和可视化：
节点使用自身时钟每 100 ms 检查一次，仿真时钟暂停时不老化。可视化仍采用最近提交的点云时间戳和对应 TF。

### 局部 2.5D 地形

默认关闭。在 `mapping.yaml` 的 `map.terrain` 下设置 `enabled: true`，并填入实际的
`tracking_height_m`：跟踪参考帧（`input.odom_child_frame`）原点在机器人正常行驶时到地面的竖直距离，单位为米，
不要误填成雷达高度。`size_xy` 默认 `[6.0, 6.0]` m、`resolution_m` 默认 `0.20` m，按建图系 XY
格网对齐后随跟踪位置移动；算法额外使用外围三圈，输出不包含外围圈。

**输入：** 复用当前一对已同步并转换到建图系的点云和跟踪位置。建图系须 Z 轴向上并与重力对齐。
地形直接读取有效点云，不读取占据体素，也不使用三维射线原点、点云抽样结果或历史点云。
算法从每格有足够回波的低高度簇取样，拟合局部平面；只接受由近车地面种子连通的地面，
再由平面求坡度、比较共享边界两侧的高度求台阶。

**输出：** `~/terrain/grid` 使用 **Best Effort / Volatile**（深度 1），每个有效输入配对发布一次，
不等待三维批次提交，不受 `visualization.enabled` 或输出 TF 影响。`header.frame_id` 是 `map.integration_frame`，
`header.stamp` 是当前点云时间。`width` 是 X 格数，`height` 是 Y 格数，X 索引变化最快。

| 字段 | 类型 | 含义 |
|---|---|---|
| `x`, `y` | `float32` | XY 格中心坐标（m），未知格也保留 |
| `z`, `slope_deg` | `float32` | 地面高程（m）和局部坡度（°）；`ground_valid=0` 时均为 `NaN` |
| `step_height_m` | `float32` | 已比较的共享边界中检出的最大绝对台阶高差（m）；有比较但未达阈值为 `0`，没有可靠边界可比较为 `NaN` |
| `ground_valid`, `step_valid` | `uint8` | 各自测量是否有效（`0`/`1`）；台阶有效只表示至少比较了一条可信边界，不代表四边均已观测 |

在 RViz 可订阅该点云，以 `slope_deg` 或 `step_height_m` 着色。输入配对或输入 TF 无效时不发布；
输入有效但没有可信地面时，仍发布同尺寸全未知网格，不沿用上一帧。单帧稀疏、遮挡、超出连通范围的落差，
以及同一 XY 列存在多个地面表面的场景，可能没有可靠结果；未知或 `step_height_m=0` 都不是可通行保证。
该层不分析粗糙度，也不发布融合后的二维占据栅格。

### C++ 复用

下游 CMake 使用 `find_package(ly_sensing REQUIRED)` 和 `target_link_libraries(your_target PRIVATE ly_sensing::core)`。头文件为 `<ly_sensing/ly_sensing.hpp>`。在 ROS 包的 `package.xml` 中还应声明 `<depend>ly_sensing</depend>`。

- `ly_sensing::LySensing(map_config)` 由调用方传入核心参数。`updateMap(cloud, tracking_position, ray_origin)` 的参数都使用建图系，单位为米；开启射线时须传入雷达原点，关闭时可传 `std::nullopt`，不清空近场。旧 `updateMap(cloud, lidar_pose)` 保持用雷达位置做跟踪和射线，并保留旧近场初始化行为。更新返回 `Committed`、`Buffered`、`WindowShifted` 或 `Rejected`。
- C++ 调用方开启 `MapConfig::fading_en` 后，须串行定期调用 `expireObstacles()` 驱动过期，返回本次清除的占据体素数。默认使用 `steady_clock`；也可用 `LySensing(map_config, clock)` 注入纳秒时钟，未就绪时返回 `std::nullopt`。
- 可用 `insideLocalMap`、`getGridType` 和 `getInfGridType` 查询；先判范围，再按 `OCCUPIED`、`KNOWN_FREE`、`UNKNOWN` 解释结果。`boxSearch` 输出占据、未知或 frontier 的体素中心，`boxSearchInflate` 查询膨胀图的占据和启用后的未知层。`isLineFree` 默认不通过未知区，且始终拒绝窗口外线段。
- `esdf()` 关闭时返回 `nullptr`。启用时先看 `hasUpdatedRegion()` 和 `getUpdatedBbox()`；`getDistance` 返回米，更新范围外返回 NaN。梯度插值还需相邻格在更新区内。同一对象的更新和查询由调用方串行执行。
- `<ly_sensing/terrain.hpp>` 提供 `TerrainAnalyzer(TerrainConfig)` 和 `analyze(cloud, tracking_position)`，无需 ROS。
  `TerrainGrid` 包含左下角 `origin_x/y`（m）、`resolution_m`、`width`、`height` 和按 `cells[y * width + x]` 存放的逐格结果。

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
- **RViz 看不到：** 先把 `Fixed Frame` 设为输出 `header.frame_id`（默认 `odom`），加入 `/ly_sensing/map/occ`、`/ly_sensing/map/inf_occ` 以及 `/ly_sensing/map/map_bound`。查看 ESDF 时用 `Intensity` 着色，并确保切片高度在 ESDF 更新盒内。
- **障碍被误清空或整体偏移：** 核对点坐标所属帧、里程计的跟踪原点、到实际雷达的外参及输入时间戳。只改帧名或加大同步阈值解决不了错误外参或时钟偏差。

安装 `package.xml` 中的测试依赖，并用上述隔离构建命令开启 `-DBUILD_TESTING=ON` 后，运行合成数据和核心回归测试：

```bash
colcon --log-base log/perception test \
  --base-paths src/perception --packages-select ly_sensing \
  --build-base build/perception --install-base install/perception
colcon test-result --test-result-base build/perception --verbose
```

本目录迁移基线为相邻 `ROG-Map/rog_map` 工作树（本地 `df59c21` 及当时已存在的本地改动）。保留了迁移文件中的上游声明，许可文本见 `licenses/`。原始 ROS 1 文件和示例不属于本包。
