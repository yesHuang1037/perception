# perception 开发约束

本文件适用于 perception 仓库，也适用于它作为其他工作区 submodule 时的开发。独立克隆时以本仓库文件为准；在完整工作区中同时遵守外层开发约束，不放宽感知与规划的隔离要求。

## 项目边界

- 目标环境为 Ubuntu 22.04、ROS 2 Humble、ament_cmake / colcon，核心 C++17，默认 Release。仓库及推荐目录名为 `perception`，ROS 包名、命名空间和导出目标分别为 `ly_sensing`、`ly_sensing`、`ly_sensing::core`。
- 接收已配准 PointCloud2 和跟踪帧 Odometry，维护局部滑动三维概率占据图、膨胀图及可选 frontier / ESDF；ROS 层负责时间配对、输入输出 TF 和可视化。
- 不承担点云配准、去畸变、LIO、定位、先验图加载、二维地图投影和路径规划，不发布 TF 或里程计。不把显示点云视为完整地图接口或机器人轮廓碰撞保证。
- 不引用 `ly_planner`、`ly_navigation` 或其他工作区源码，不以外层工作区存在为前提；通过已安装依赖、消息和显式 TF 接入上游。
- 未明确要求时，不改变概率更新、体素索引、滑窗、膨胀、ESDF、坐标及时间语义，不隐式修改精度参数和默认启动行为。

## 与 planner 隔离

- 本包未构建、依赖缺失、编译或测试失败、未启动及运行退出，都不能影响外层 `ly_planner` 的独立构建、启动和运行。
- 不修改 planner 源码、配置、默认 launch、构建产物和调试进程；不向 planner 添加本包的强制依赖。未来接入通过单独的可选适配层，保留 planner 原入口。
- 依赖安装限定本仓库，不升级、替换或卸载 planner 正在使用的共享依赖。编译设置使用 CMake 目标级属性，不全局改变编译器、标准、搜索路径和动态库环境。
- 仅构建本包；构建、安装和日志限定在工作区 `build/perception`、`install/perception`、`log/perception`。禁止清理整个工作区的 build / install / log，不覆盖外层安装环境脚本。
- 验证使用独立终端与明确的 ROS domain / 命名空间，不停止其他调试节点，不批量杀死 ROS 进程，不向正在使用的调试环境注入数据；构建限制并行度。

## 代码风格

- 优先遵循局部风格；新增自有代码使用四空格、不用 Tab，建议 100 列。类型 PascalCase，函数 camelCase，变量 snake_case，私有成员后缀 `_`，命名空间小写；上游算法命名保持兼容。
- 新增自有头文件使用 `.hpp` 和 `#pragma once`，实现使用 `.cpp`；已有上游 `.h` 不为排版改名。显式包含所需依赖，公共头文件能够独立包含。
- 核心不依赖 ROS，可使用已声明的 Eigen / PCL；参数读取、消息转换、TF 和发布留在 ROS 层。公共配置集中校验，非法配置明确报错，不静默使用替代值。
- 使用 RAII 和明确所有权，内部辅助函数放匿名命名空间。地图更新与查询由调用方串行执行；新增并发必须明确锁、快照和退出顺序，禁止无保护共享可变地图。
- 中文注释说明当前功能、接口、坐标系、单位和必要数学依据，不逐行复述或记录开发过程。新增自有文件可使用 `@file`、中文 `@brief`。
- 不保留 ROG-Map 等上游文件的版权、许可和必要声明，保留 `licenses/`；不得用统一文件头覆盖上游声明，不批量改写第三方数学实现。
- 新改动目标使用 `-Wall -Wextra -Wpedantic`，不启用 fast-math，不全局抑制警告。仅格式化涉及的代码，有格式配置时遵循配置，否则保持局部排版。

## 目录与配置

- `include/ly_sensing/`：公共地图入口和地图核心类型；`src/core/`：地图算法；`src/ros/`：参数、消息、TF 和可视化适配。
- `config/input.yaml`：输入话题、跟踪帧、雷达帧、TF 等待和同步；`mapping.yaml`：建图系、窗口、过滤、射线、概率及可选地图层；`visualization.yaml`：输出系、话题和显示频率。不要把算法参数藏进 launch 或 shell。
- `launch/` 通过 ROS 包索引查找安装配置，允许显式指定外部配置和 `use_sim_time`。不硬编码开发机绝对目录，不依赖相邻仓库或当前工作目录寻找运行资源。
- `test/` 保存可提交的测试源码，不忽略整个测试目录；`docs/` 保存接口和验证记录；README 保持可独立执行的构建、启动说明。
- 录包、大型点云、地图、构建和运行产物不提交；临时分析放 `/tmp` 或明确忽略的产物目录。保留与任务无关的已有改动。

## 坐标、时间与地图语义

- 消息 frame 必须如实表示点坐标和里程计位姿；`input.odom_child_frame` 匹配 Odometry 子帧。输入按消息时间转换到建图系，不只修改 frame 标签。
- 跟踪位置用于滑窗和 ESDF，雷达原点用于射线，两者不能混用。射线启用时必须提供真实原点和有效外参；多雷达融合点云不默认拥有共同发射原点。
- 时间戳有效、非零且同一时钟基准，近似同步默认最大间隔 50 ms。不退回最新 TF、最新里程计或 `now()`，不通过放宽同步掩盖外参或时钟错误。
- 严格区分占据、已知空闲、未知、窗口外及 ESDF 未更新范围。窗口外不视为安全区，膨胀图无障碍不代表已知空闲；ESDF 范围外 NaN 不替换成可通行距离。
- 输出取最近提交批次的点云时间，同轮使用同一时刻的 TF。输出变换失败只跳过显示，不影响核心建图；没有新提交时不使用最新 TF 重投影旧快照。

## 构建与验证

推荐将本仓库放在任意独立 ROS 工作区的 `src/perception`，无需克隆完整 ly_sensing 工作区。以下命令在该工作区根目录执行，依赖安装按需限定 `--from-paths src/perception`：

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

- 当前 CMake 声明了 `test/test_map_update.cpp` 和 `test/test_tf_pipeline.py`，工作树尚缺这些文件，因此示例关闭测试。补齐文件及依赖后开启 `BUILD_TESTING=ON`，在相同隔离目录运行本包测试；关闭测试不等于测试通过。
- 先验证本包；修改地图核心关注索引边界、滑窗、概率、射线、未知区、膨胀与 ESDF 范围，修改 ROS 层关注时间、TF、消息字段、QoS 和失效恢复。
- 优先合成数据与只读回放，不擅自启动硬件、修改原始录包或操作 PTP / 系统时钟。算法和性能改动使用同一输入、冻结配置及有效基线。
- 验证记录区分编译、单测、节点启动、合成输入、真实回放和硬件实测，说明未运行项；纯文档修改只做相应文档检查，不宣称运行回归。

## Git 与工作区引用

- perception 是独立仓库，默认开发分支 `main`。只修改感知时在本仓库提交并推送，不需要下载外层工作区；推送权限不足时通过自己的 fork 和 PR 合入原仓库。
- 外层工作区通过 submodule 固定引用本仓库的一个提交；本仓库 push 不会自动推进外层版本。外层验证后再提交新的 submodule 引用，先推 perception，再推工作区。
- `git submodule update` 后可能处于 detached HEAD。开发前先检查状态，再切换 `main` 或创建开发分支；已有未提交修改先保存，不使用强制 checkout、reset 或 clean。
- 仅文档、配置或源码确需更新时提交对应文件，不顺带提交他人改动。完整双仓库命令见外层工作区 `SUBMODULES.md`；本仓库独立克隆时仍保留全部感知开发规范。
