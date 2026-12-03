# ly_sensing：激光雷达局部三维感知

`ly_sensing` 从 ROG-Map 的 ROS 1 核心迁移而来。它接收**已配准的激光雷达点云**与**同一地图坐标系下的雷达位姿**，维护局部三维占据图和障碍物膨胀图。可选输出 frontier 和 ESDF。它不是里程计，不做去畸变、TF 变换、二维投影、导航规划或全局地图保存。

## 1. 构建与启动

以下命令在**包含 `src/ly_sensing` 和 `ROG-Map` 的工作区根目录**执行。本包目标为 Ubuntu 22.04、ROS 2 Humble。需要本机已有 `colcon`、`rosdep`；如果尚未初始化 `rosdep`，首次需 `sudo rosdep init` 和 `rosdep update`。

```bash
source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src --rosdistro humble -r -y
colcon build --base-paths src --packages-select ly_sensing
source install/setup.bash
ros2 launch ly_sensing ly_sensing.launch.py
```

`--base-paths src` 限定包发现目录，不会编译旁边的 ROS 1 工程或示例。没有雷达也能启动；节点会报告正在等待的两个话题，不会在首次有效地图更新前发布空地图。新终端运行检查命令前也要加载 Humble 和本工作区的 `install/setup.bash`。

## 2. 接入现有雷达和里程计

**先确认里程计位姿的原点就是雷达。** 节点把 `Odometry.pose.position` 用作射线起点及滑动窗口参考位置。若上游发布的是车体或 IMU 位姿，先在上游应用外参得到雷达位姿。仅改 `child_frame_id` 或 YAML 里的名称不会变换位姿。否则射线可能错误清空障碍前的栅格。

1. 确认你的上游已经去畸变（若需要）并把点坐标配准到地图系。点云的 `header.frame_id`、里程计的 `header.frame_id` 和 `input.map_frame` 必须一致。如果实际公共坐标系叫 `odom` 或 `camera_init`，填写实际值；不要只修改消息标签来掩盖两个坐标系不一致。
2. 在 `config/input.yaml` 中填写实际输入话题、地图系和雷达位姿的 `Odometry.child_frame_id`。例如上游发布 `/cloud_registered` 和 `/lidar_slam/odom`，就改 `input.cloud_topic`、`input.odom_topic` 为这两个绝对话题名。
3. 两路消息必须有同一时间基准上的有效非零 `header.stamp`。默认允许 **50 ms** 的时间差，节点用 `ApproximateTime` 配对；没有配对不会建图。节点不取“最新收到的里程计”替代缺失配对，也不插值。点云要求 `float32 x/y/z`，非有限点会被丢弃；默认不要求 `intensity`。启用强度过滤时才要求 `float32 intensity`。
4. 调试时直接加载编辑后的源码配置，无需每次重编译：

   ```bash
   ros2 launch ly_sensing ly_sensing.launch.py \
     input_config:="$(pwd)/src/ly_sensing/config/input.yaml"
   ```

   `mapping_config`、`visualization_config` 同样支持分别覆盖；不指定时使用安装目录里的默认文件。建图与接入参数为启动时配置，修改后重启节点。使用外部 `/clock` 时可设置 `use_sim_time:=true`；这不改变按输入消息时间戳配对的规则。

## 3. ROS 话题

| 方向 | 默认话题 | 类型 | 说明 |
|---|---|---|---|
| 输入 | `/ly_sensing/input/cloud` | `sensor_msgs/msg/PointCloud2` | 已配准激光雷达点云 |
| 输入 | `/ly_sensing/input/odom` | `nav_msgs/msg/Odometry` | 地图系下的雷达位姿 |
| 输出 | `/ly_sensing/map/occ` | `sensor_msgs/msg/PointCloud2` | 概率图的占据体素中心 |
| 输出 | `/ly_sensing/map/inf_occ` | `sensor_msgs/msg/PointCloud2` | 障碍物膨胀体素中心 |
| 可选 | `/ly_sensing/map/unk` | `sensor_msgs/msg/PointCloud2` | `visualization.publish_unknown` 开启时发布 |
| 可选 | `/ly_sensing/map/inf_unk` | `sensor_msgs/msg/PointCloud2` | 还需开启 `map.inflation.unknown_enabled` |
| 可选 | `/ly_sensing/map/frontier` | `sensor_msgs/msg/PointCloud2` | 开启 `map.frontier.enabled` 时发布探索边界 |
| 可选 | `/ly_sensing/map/esdf`、`/ly_sensing/map/esdf/neg` | `sensor_msgs/msg/PointCloud2` | 开启 `map.esdf.enabled` 时发布水平切片；`intensity` 用于显示着色，不是原始距离接口 |
| 输出 | `/ly_sensing/map/map_bound` | `visualization_msgs/msg/MarkerArray` | 局部窗（橙）、显示盒（紫）、最近更新候选范围（绿）、可选 ESDF 范围（蓝） |

默认输入是 **Best Effort / Volatile**，两个输入都用传感器数据 QoS；输出是 **Reliable / Volatile**。禁用 `visualization.enabled` 后不会创建地图输出发布器，底层更新照常。输出按显示频率发布，用 `input.map_frame` 标注，时间戳取**最近一次提交批次的点云时间**，不是当前时间。没有新数据时最后一张图可能持续显示，不能把收到输出等同于地图仍新鲜。

## 4. 模块与参数

```text
已配准 PointCloud2 ─┐
                     ├─ 时间配对 → LySensing → ProbMap → ROS 2 可视化
雷达 Odometry ──────┘                         ├─ SlidingMap：维护窗口与索引
                                               ├─ RayCaster：遍历射线，生成 hit/miss
                                               ├─ InfMap / CounterMap：粗格汇总和增量膨胀
                                               ├─ FreeCntMap：可选 frontier 的邻域计数
                                               └─ ESDFMap：可选的局部有符号距离场
```

- `input.yaml`：输入话题、地图帧、雷达子帧、时间同步。先确认时钟和帧名，再调整同步时间差。
- `mapping.yaml`：地图大小、分辨率、虚拟地面/顶面、滑动阈值、点过滤、射线、概率模型及可选层。`map.size` 是 XYZ 全长，分辨率越高、范围越大，占用内存越多。`map.raycasting.batch_size` 大于 `1` 时会等若干对输入才提交。雷达出窗时，滑动模式先移动窗口，下一组有效输入才继续融合；固定模式会拒绝窗外位姿。关闭射线投射不会建立沿射线的自由观测，但保留了原版首次提交的近场初始化。
- `visualization.yaml`：话题、发布频率、显示盒和 ESDF 高度切片。显示盒小于建图范围只会裁剪显示，不会裁剪数据融合；排查时可先关闭未知图、frontier、ESDF，减少计算和显示负载。

**地图语义：** 未知不是空闲，窗口外不是已经观测过的安全区，滑出窗口的数据也不是全局历史。障碍膨胀层没有障碍时，仍可能落在原始概率图未知区。frontier 只是未知和已知自由空间的边界，不会产生探索目标。需要完整地图语义的进程应使用 C++ 查询，而不是解读 RViz 点云。

### C++ 复用

下游 CMake 使用 `find_package(ly_sensing REQUIRED)` 和 `target_link_libraries(your_target PRIVATE ly_sensing::core)`。头文件为 `<ly_sensing/ly_sensing.hpp>`。在 ROS 包的 `package.xml` 中还应声明 `<depend>ly_sensing</depend>`。

- `ly_sensing::LySensing(map_config)` 由调用方传入核心参数。`updateMap(cloud, pose)` 的点云和雷达位姿必须已处于同一地图系，坐标单位为米。更新返回 `Committed`、`Buffered`、`WindowShifted` 或 `Rejected`；不是每次调用都提交数据。
- 可用 `insideLocalMap`、`getGridType` 和 `getInfGridType` 查询；先判范围，再按 `OCCUPIED`、`KNOWN_FREE`、`UNKNOWN` 解释结果。`boxSearch` 输出占据、未知或 frontier 的体素中心，`boxSearchInflate` 查询膨胀图的占据和启用后的未知层。`isLineFree` 默认不通过未知区，且始终拒绝窗口外线段。
- `esdf()` 关闭时返回 `nullptr`。启用时先看 `hasUpdatedRegion()` 和 `getUpdatedBbox()`；`getDistance` 返回米，更新范围外返回 NaN。梯度插值还需相邻格在更新区内。同一对象的更新和查询由调用方串行执行。

## 5. 自检与排查

```bash
ros2 node info /ly_sensing
ros2 param get /ly_sensing input.map_frame
ros2 topic info -v /ly_sensing/input/cloud
ros2 topic info -v /ly_sensing/input/odom
# 接入真实数据后查看首个已提交地图的元信息（用 Ctrl-C 退出持续查询）
ros2 topic echo /ly_sensing/map/occ --field header
```

- **节点存在但没有地图：** 先看 `node info` 中的解析话题和实际发布者是否一致，再用 `topic info -v` 检查类型和 QoS。查看上游两个 `header.stamp` 是否在同一时钟基准、差值是否小于同步上限。检查两个 `frame_id` 和 `child_frame_id`，以及雷达高度是否在配置范围内。同步未配对时不会使用旧位姿更新。
- **RViz 看不到：** 设置 `Fixed Frame` 为 `input.map_frame`（默认 `map`），加入 `/ly_sensing/map/occ` 和 `/ly_sensing/map/inf_occ` 的 `PointCloud2`、`/ly_sensing/map/map_bound` 的 `MarkerArray`。先确认有障碍物落在射线与显示范围内。查看 ESDF 时使用 `Intensity` 着色，并确保切片高度落在 ESDF 更新盒内。
- **障碍被误清空或整体偏移：** 首先核对点云与位姿是否真的使用同一坐标系、位姿是否真的位于雷达原点，再核对同步。只改 YAML 帧名或加大同步阈值不会解决外参或时钟偏差。

本目录迁移基线为相邻 `ROG-Map/rog_map` 工作树（本地 `df59c21` 及当时已存在的本地改动）。保留了迁移文件中的上游声明，许可文本见 `licenses/`。原始 ROS 1 文件和示例不属于本包。
