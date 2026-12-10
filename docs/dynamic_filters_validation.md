# 动态障碍密度与面积过滤验证

验证日期：2026-12-11。环境：Ubuntu 22.04.5、ROS 2 Humble、GCC 11.4、Release、C++17。
输入为可重复的合成点云、合成先验及定位状态，没有启动硬件或回放真实录包。

## 参数与输入基线

- 原有行为契约测试显式关闭两层新增过滤，其余原有断言保留。
- 默认配置集成测试继承实际安装 YAML：5 cm 体素及二维格、抽样步长 2、逐帧提交、5 秒 fading。
- 新增过滤默认值为半径 0.15 m、核心点最少 6 点（含自身）、最小投影面积 0.02 m²。
- 集成测试显式配置 Z 偏移为 `[-0.25, 0.25]` m；不修改工作树已有的 Z 参数。
- 固定输入包含 3 个先验匹配体素、9 格平面障碍、3 个稀疏噪声体素、6 个同 XY 不同高度的体素。
  按原有步长重复输入观测，保留 21 个结构体素；密度过滤保留 15 个障碍体素；二维结果保留 9 格。
  调试开关及话题重命名三种配置的二维结果完全相同。

## 构建与测试

在工作区根目录的新终端执行；先清除继承的其他工作区 overlay，只加载 Humble。
构建使用 `MAKEFLAGS`，避免 colcon 为 Make 自动追加宿主机全部核数。

```bash
unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH LD_LIBRARY_PATH PYTHONPATH
source /opt/ros/humble/setup.bash
MAKEFLAGS="-j2 -l2" CMAKE_BUILD_PARALLEL_LEVEL=2 colcon --log-base log/perception build \
  --base-paths src/perception --packages-select ly_sensing \
  --build-base build/perception --install-base install/perception \
  --symlink-install --executor sequential \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON
source install/perception/local_setup.bash
ROS_DOMAIN_ID=213 ROS_LOCALHOST_ONLY=1 ROS_LOG_DIR=/tmp/ly-sensing-density-tests \
  CTEST_PARALLEL_LEVEL=1 colcon --log-base log/perception test \
  --base-paths src/perception --packages-select ly_sensing \
  --build-base build/perception --install-base install/perception \
  --executor sequential --event-handlers console_direct+
colcon test-result --test-result-base build/perception --verbose
```

结果：隔离构建通过；CTest 12/12 入口通过，汇总 62 tests、0 errors、0 failures、0 skipped。
动态核心 18 个测试通过，覆盖 DBSCAN 核心/边界点、闭球半径边界、自身计数、仅差分点参与邻域、
输入顺序、开关、空输入；面积覆盖八邻域、阈值相等、浮点容差、地图边缘、同 XY 不重复计数、
高度裁剪和闭运算前过滤。ROS 测试覆盖安装 YAML、参数错误、输出一致性及原有失效恢复行为。
地图更新、fading、TF、可视化和地形的现有回归均通过。

首次沙箱内 ROS 测试因 DDS 套接字权限受限未能完成，最终结果来自沙箱外独立 domain 213 的完整运行。
本地 `mapping.yaml` 已启用 terrain，而动态入口仍要求关闭 terrain；测试在自身参数中显式关闭，
保留本地配置。实际动态启动须通过 `mapping_config` 指定关闭 terrain 的配置。

## 验证范围

未修改 planner 或其构建产物，未执行 planner 回归。未做真实录包、硬件、性能或精度评估，
默认过滤阈值尚未标定。密集且面积较大的地面波动可能保留，真实小障碍可能被删除。
