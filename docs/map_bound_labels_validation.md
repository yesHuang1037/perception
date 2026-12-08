# map_bound 白色语义文字验证

验证日期：2026-12-07。环境为 ROS 2 Humble、GCC 11.4、Linux 6.8.0-149-generic，
使用 Release 和 `BUILD_TESTING=ON`。仅发现、构建和测试 perception，构建并行度为 2。
从干净进程环境加载 Humble，运行测试时额外加载本包的隔离安装环境；未加载 planner overlay。

## 执行命令

在工作区根目录的新终端执行，运行输入为合成数据：

```bash
source /opt/ros/humble/setup.bash
CMAKE_BUILD_PARALLEL_LEVEL=2 colcon --log-base log/perception build \
  --base-paths src/perception --packages-select ly_sensing \
  --build-base build/perception --install-base install/perception \
  --symlink-install --executor sequential \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON
source install/perception/local_setup.bash
ROS_DOMAIN_ID=173 ROS_LOCALHOST_ONLY=1 ROS_LOG_DIR=/tmp/ly_sensing_bounds_labels_ros \
  colcon --log-base log/perception test \
  --base-paths src/perception --packages-select ly_sensing \
  --build-base build/perception --install-base install/perception \
  --executor sequential --event-handlers console_direct+ \
  --ctest-args -j1 --output-on-failure
colcon test-result --test-result-base build/perception --verbose
```

沙箱内首次构建在 CMake 配置完成后停滞，终止该次命令后，经授权在沙箱外重跑上述隔离构建及测试。
未停止其他调试节点，未修改共享依赖或工作区聚合安装脚本。

## 结果与覆盖

- 构建通过；保留上游头文件中已有的未使用参数及静态函数警告，未全局压制警告。
- CTest 7 组测试全部通过；`colcon test-result` 汇总为 35 tests、0 errors、0 failures、0 skipped。
- `test_tf_pipeline.py`：默认无 ESDF 时有三个框及三个白色文字 Marker；检查文字内容、类型、
  namespace、唯一 ID、白色不透明颜色、0.22 m 字高，以及三个顶角锚点和 0.2 m 高度偏移。
  同时检查旋转、平移后的输出位置、frame、时间戳，以及新 TF 到来后仍使用旧快照时刻。
- `test_visualization.cpp`：通过 ROS MarkerArray 发布和订阅验证 ESDF 初始无有效区域时发送
  DELETE，提交合成点云后发送第四个框及文字，显式使 ESDF 区域失效后再次同步 DELETE。
  使用倾斜输出系检查蓝色标签的顶角位置，确认高度偏移先在建图系计算再变换。
- 现有地图更新、fading、地形核心及 ROS 管线回归通过；Python 语法与 Git 空白检查通过。

## 未执行项

终端未设置 `DISPLAY` / `WAYLAND_DISPLAY`，未运行 RViz 界面检查，因此未实测文字朝向相机、
遮挡及可读性效果；朝向采用标准 `TEXT_VIEW_FACING` 类型。未做真实录包回放或硬件实测。
本次未修改 planner 或共享联调接口，未重跑 planner 构建与运行回归。
