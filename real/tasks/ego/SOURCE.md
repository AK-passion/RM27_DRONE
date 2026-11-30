# EGO-Planner 来源与集成边界

算法来自 [ZJU-FAST-Lab/ego-planner-swarm](https://github.com/ZJU-FAST-Lab/ego-planner-swarm)，分支 `ros2_version`，固定提交 `23a8d5a191711dd65633df689bd00f55d4dea8f9`。感谢 Xin Zhou、Jiangchao Zhu、Hongyu Zhou、Chao Xu、Fei Gao 及上游贡献者。本目录代码按 GPL-3.0 分发，完整许可见 [LICENSE](LICENSE)；带有 Fast-Planner/LGPL 等原始声明的文件继续保留其声明。

引用：Xin Zhou et al., “EGO-Planner: An ESDF-free Gradient-based Local Planner for Quadrotors”, IEEE Robotics and Automation Letters, 2021；“EGO-Swarm: A Fully Autonomous and Decentralized Quadrotor Swarm System in Cluttered Environments”, ICRA 2021。

## 本目录内容

`real/tasks/ego/` 是 `ws/src/rm_ego_planner/`（ROS 2 版本）在 `real/` 纯 C++17 实机管线中的移植，二者算法一致：

| 本目录 | 上游对应 |
|---|---|
| `local_map.hpp` | `include/rm_ego_planner/local_map.hpp`（仅改 include 与注释） |
| `local_planner.hpp` / `local_planner.cpp` | `src/ego_local_planner_node.cpp`（节点与 RViz 发布层替换为进程内类） |
| `vendor/bspline_opt/` | `vendor/bspline_opt/`（`uniform_bspline`、`lbfgs`、`gradient_descent_optimizer` 基本原样；`bspline_optimizer` 去 ROS 参数/目标预测器） |
| `vendor/path_searching/` | `vendor/path_searching/`（局部 A*，去 ROS 与时钟） |
| `vendor/plan_env/grid_map.h` | `vendor/plan_env/grid_map.h`（去节点，`initMap(double resolution)`） |
| `vendor/plan_manage/` | `vendor/plan_manage/`（规划管理器，配置结构体 + 显式时间戳） |
| `vendor/traj_utils/` | `vendor/traj_utils/`（`plan_container.hpp`、`polynomial_traj`；可视化与目标预测器未移植） |

上游未移植的部分：`plan_env/obj_predictor.*`、`traj_utils/planning_visualization.*`、无人机模拟器、多机网络与轨迹控制器。当前采用单机避障，不启用目标运动预测或集群协同。

## 无 ROS 适配

- 不包含 `rclcpp`、`geometry_msgs`、`visualization_msgs`、`nav_msgs`、`std_msgs`、`sensor_msgs`、`tf2`、`rm_drone_msgs`。
- 时间统一为调用方单调时钟的 `double` 秒：`reboundReplan`、`EmergencyStop`、`planGlobalTraj(Waypoints)`、`updateTrajInfo` 都显式接收时间戳；求解耗时用 `std::chrono::steady_clock` 测量。`rclcpp::Time`/`Duration` 已从 `plan_container.hpp` 中移除。
- ROS 参数改为配置结构体：`EgoConfig`（`local_planner.hpp`）、`PlanParameters` 与 `BsplineOptimizerConfig`（`bspline_optimizer.h`）。默认值与 `ws/src/rm_ego_planner/config/ego.yaml` 一致；`loadEgoConfig` 读取 `real/configs/main.yaml` 的 `ego:` 段。
- ROS 日志改为 `ego_log.hpp` 中的 `EGO_LOG_INFO/WARN/ERROR`（`std::fprintf(stderr, ...)`）。上游 `cout` 调试输出已收敛为有意义的告警/信息，不再输出 ANSI 颜色转义。
- 可视化不再实现：`LocalPlanner::observedObstacles()` 把在线观测障碍交给调用方按需显示；轨迹本身由 `Output::trajectory` 返回。
- 无 TF：深度点云与传感器原点由通信层转换到 `map` 后传入；里程计姿态为 `map <- body`，机体角速度/线速度按 body 系给出。`sensor_frame` 参数不再存在。
- 代码使用 C++17（`std::optional`、`std::unique_ptr`、`std::vector` 替代上游变长数组）。

## 构建包含路径

`local_map.hpp` 使用 `"planning/planning.hpp"`，vendor 头文件使用 `<bspline_opt/...>` 等包名路径，因此编译本目录及使用方需要以下 include 根：

```
real/
real/tasks/ego/vendor/bspline_opt/include
real/tasks/ego/vendor/path_searching/include
real/tasks/ego/vendor/traj_utils/include
real/tasks/ego/vendor/plan_env/include
real/tasks/ego/vendor/plan_manage/include
```

Eigen 与 yaml-cpp 为外部依赖；`ego_log.hpp` 通过 `"ego/ego_log.hpp"` 引用，故 `real/` 必须位于 include 路径中。

## 与 ROS 节点的行为差异（仅接口层）

1. `onGoal` / `onContactGoal` 只入队，真正的时效、容差、request id 与取消逻辑在下一次 `update()` 用该 tick 的 `now_s` 执行（与 ROS 回调同一判定，最多晚 50 ms）；两次 tick 之间的多条目标以最后一条为准。
2. 节点在发现制动范围内障碍时会先发布一次 `blocked` 状态再优化；进程内 `update()` 只有一次返回，因此同一组状态字段随本次 `Output` 返回，调用方需在收到 `blocked` 时执行自己的刹停保护。
3. 暂停（同一时刻重复 tick）时节点不发布状态；`update()` 仍返回填好的 `status`，便于调用方统一处理。
4. `reset()` 对应节点的 `ego/map_reset` 回调，并按 `EgoConfig`/`LocalPlanner` 注释的“世界复位”语义额外清空里程计有效位、接触许可、请求与失败计数；世界时钟回退分支会丢弃回退前排队但未融合的点云/目标。
5. `PointCloudView` 没有 PointCloud2 的宽高/字段信息，因此畸形检查改为：时间戳、空点云、非有限原点、点数上限。采样仍受 `pixel_stride` 与 `max_rays` 硬上限约束，但步进作用在**扁平点数组**上，而不是 ROS 版本的图像行列二维格点：同一 `pixel_stride` 下实际融合的射线密度可能高于原版（小点云最多约 `pixel_stride` 倍）。`min/max range` 与超距射线截断保持不变。需要严格复现原密度时，应由通信层降采样为规则行列点云。
6. 节点在图像时刻 TF 缺失时会保留待处理点云等待重试；本移植无 TF，点云已在地图系，因此无效点云直接丢弃并记录 `cloud_error_`。`PointCloudView` 以值拷贝暂存最近一帧（上游用消息共享指针），融合仍在 `update()` 内完成；若通信层已降采样，可进一步减少该拷贝。
7. 管理器中的函数级 `static`（首次调用标志、强制多项式、replan 计数、耗时统计）改为成员变量，行为对单实例不变，避免多实例互相污染。
8. 局部 A*、`UniformBspline`、L-BFGS 的算法、代价函数、反弹/细化与 distinctive trajectory 逻辑未改动；仅把 `double q[variable_num_]` 变长数组改为 `std::vector<double>`（C++17 可移植性），并给 `calcSwarmCost` 增加空 swarm 缓冲保护。
9. `loadEgoConfig` 与 `LocalPlanner` 构造函数沿用节点的启动期校验（栅格范围、膨胀、限速、超时、可达半径等），非法配置返回 `false` / 抛出 `std::invalid_argument`；另外要求 `optimization_order == 3`，因为移植后的轨迹校验与三次均匀 B 样条实现只支持三次。
10. `ContactGoal` 直接携带装甲面法向与 `valid` 许可位，合法性检查用“轴向可归一化”替代上游的四元数有限性检查；接触面例外与制动截断逻辑不变。

接口与验收背景见仓库 `docs/navigation.md`；本移植不改变“任务层是唯一设定点发布者”的边界。
