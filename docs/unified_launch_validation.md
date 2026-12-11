# 统一感知 launch 验证记录

日期：2026-12-11。Ubuntu 22.04 / ROS 2 Humble，Release，最多两个编译任务。
仅发现、构建与安装 perception，使用 `build/perception`、`install/perception`、`log/perception`。
测试使用独立 `ROS_DOMAIN_ID=216`、`ROS_LOCALHOST_ONLY=1`，未操作现有调试节点。

## 配置及启动行为

统一入口为 `ly_sensing.launch.py`；旧 `dynamic_obstacles.launch.py` 仅转发至统一入口。
新加 `dynamic.enabled: false`，保持普通统一入口原有的建图选择；当前 `terrain.enabled: true` 保持不变。
两个开关只在启动时决定进程选择。现有差分开关、Z 偏移、跟踪高度、几何阈值及输入话题未调整。

| dynamic.enabled | terrain.enabled | 创建的节点执行文件 |
|---|---|---|
| false | false | ly_sensing_node |
| false | true | ly_sensing_node、terrain_analysis_node |
| true | false | dynamic_obstacles_node |
| true | true | dynamic_obstacles_node、terrain_analysis_node |

动态节点自带 ROG-Map，统一入口不会同时创建普通建图节点。
`dynamic.difference_enabled` 仍只控制内部先验差分，当前随包配置为 false；启用动态总开关不改变此值。
独立地形只接收 input 与 terrain 参数文件，继续直接读取上游点云。

## 验证结果

- 隔离构建及安装通过。
- 新增 `test_unified_launch.py`：两项测试通过，CTest 耗时 0.73 s。
  四种组合在独立命名空间中真实启动，核对节点集合、地图／动态／地形发布器数量、
  点云订阅数量与 `use_sim_time` 传递。每种组合只创建一个建图实例；地形关闭时无地形进程和发布器。
- 两个地形实例都由合成上游点云和里程计生成 24 字节布局的 grid，保留输入时间戳 100 s；
  无需定位状态或动态地图提交。合成点为 3×3 水平点阵，间隔 0.05 m，Z=0。
- 覆盖旧入口转发及外部配置传递、节点专属 YAML 与命名空间匹配、非法开关类型及非法 package URI。
  总开关或差分关闭时，不解析测试中故意不存在的先验包；启用时可解析已安装包资源。
- 原有 14 项 CTest 全部通过，耗时 62.35 s，覆盖动态障碍、地形、地图、fading 和 TF。
  合计 15 项 CTest、79 个测试，0 errors / 0 failures / 0 skipped。
- `git diff --check` 通过。本次仅改变启动组织与配置接口，不作为真实稀疏点云效果验证。

日志：`/tmp/unified-launch-build.log`、`/tmp/unified-launch-focused-test.log`、
`/tmp/unified-launch-regression.log`；ROS 日志位于 `/tmp/unified-launch-regression-ros`。
