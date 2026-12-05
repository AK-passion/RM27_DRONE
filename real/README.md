# real/ — 无 ROS 的实机 C++ 工程

本目录把 `ws/src/` 中除通信以外的算法迁移成独立的 C++17 模块：**不依赖 ROS 2、Gazebo、RViz、tf2 或消息定义**，只保留 Eigen / OpenCV / yaml-cpp / 可选 OpenVINO / 可选 OpenVINS。

## 迁移范围

| 原 ROS 包 / 节点 | 实机模块 | 说明 |
|---|---|---|
| `rm_drone_control/include/*` | `control/` | 场地地图、故障策略、数学工具 |
| `rm_drone_planner/src/planning.cpp` | `planning/planning.*` | 占据栅格、A*、minimum-snap |
| `tasks/mission/mission.*` | 实机任务 | 起飞、巡航、搜索、返航、降落状态机，飞行主循环待接入 |
| `rm_drone_vision/src/yolo_*.cpp` | `vision/yolo_*` | OpenVINO YOLO11 解码与推理 |
| `rm_drone_vision/src/armor_detector_node.cpp` | `vision/armor_detector.*` | 灯条/关键点 → PnP → map 位姿、深度平面校正 |
| `rm_drone_vision/src/landing_detector_node.cpp` | `vision/marker_landing.*` | 改为单目 ArUco/AprilTag PnP 降落反馈（原下视 RGB-D H 平台实现已移除） |
| `runtime/` | `runtime/` | 单相机进程内运行时 |
| `real/tasks/vio` | `tasks/vio` | 单目 OpenVINS 适配（可选构建） |
| `real/io` | `io` | 既有相机/串口驱动，属通信与硬件接入层，保持原样 |

## 实机硬件前提（已确认）

- **整机只有一颗彩色单目相机，固定斜下视安装**，没有双目、没有下视相机、没有深度相机。
- 同一路彩色图像同时供：VIO（转灰度）、装甲识别（彩色）、降落 ArUco/AprilTag（彩色）。
- 因此：
  - VIO 只能是单目；`tasks/vio/replay` 强制 `num_cameras == 1`。
  - 装甲识别不能使用 `use_depth_guidance`，深度平面法向校正不可用。
  - 降落改为同一颗相机的 ArUco/AprilTag 单目 PnP（`vision/marker_landing.*`）；旧的 RGB-D H 平台实现已删除。
- 相机内参、相机-IMU 外参、相机-机体系外参必须来自同一份实机标定，不能分别沿用仿真值。
- **传感器只有 VIO 和 IMU**：没有 ToF、气压计、深度或下视相机。

### 只有 VIO + IMU 的定位边界

单目 VIO 在 IMU 激励后可以提供米制尺度，但**高度没有独立的绝对观测**：

- 起飞前用机库已知高度初始化，静止时靠 ZUPT 保持；起飞后高度主要由 VIO/IMU 推算。
- 固定装甲地标更新包含三维平移，飞近已知装甲时能对高度提供有限约束；降落阶段 ArUco 标记
  提供最终相对高度和绝对位置。
- 在既看不到固定装甲、也没有降落标记的长航段，垂直漂移无法被独立校正。任务的高度门限、
  场地顶棚和软围栏都使用这个估计高度，因此实机必须实测漂移；若漂移超出安全范围，应增加
  测距传感器（ToF/激光）或限制航段长度，不能假设 VIO 高度长期准确。
- `mission.require_landing_vision: true` 保证看不到 ArUco 标记时不盲降；标记丢失时任务保持
  高度并报告失败，而不是把“没有观测”当成零误差。
- `runtime.onTof()` / `onBarometer()` 接口保留，但本机不调用；以后加传感器时在 `main.yaml`
  打开 `use_tof` / `use_barometer` 即可。

**明确不迁移**（属通信/宿主层）：

- ROS 2 话题、DDS、`rclcpp`、TF 广播/查询、`cv_bridge`、消息包 `rm_drone_msgs`。
- PX4 桥（`px4_bridge_node.cpp`）、uXRCE-DDS、UART 协议、遥控/裁判链路。
- Gazebo/RViz/图像窗口等仿真与显示设施。
- 仿真真值（`mode=gt`）与仿真时钟暂停逻辑；实机模块只接受单调时钟。
- 双目/多目相关配置与模式（Real 分支已全局移除）。

宿主层需要负责：传感器读取、图像/点云时间同步、坐标变换到 `map`、把本目录 API 的输入填好、把输出送到飞控/日志/遥测。每个模块的输入时间戳都使用**同一单调时钟的秒**。

## 数据流

相机和 IMU 输入 OpenVINS，输出局部位姿。ArUco 单独输出标记相对位姿。实机任务状态机和规划模块尚未接入主程序的飞行循环。

## 构建

Ubuntu 22.04 / 24.04，依赖：

```bash
sudo apt install build-essential cmake libeigen3-dev libyaml-cpp-dev libopencv-dev libboost-dev libboost-system-dev libboost-filesystem-dev libboost-thread-dev libboost-date-time-dev libceres-dev
# 启用 YOLO 时需要 OpenVINO C++ Runtime。
```

```bash
cmake -S real -B real/build -DCMAKE_BUILD_TYPE=Release \
  -DRM_ENABLE_OPENVINO=ON -DRM_ENABLE_VIO=ON
cmake --build real/build -j"$(nproc)"
# 没有 VIO/OpenVINO 时可先只构建算法与测试：
cmake -S real -B real/build -DRM_ENABLE_OPENVINO=OFF -DRM_ENABLE_VIO=OFF
```

回归测试（在仓库根目录执行）：

```bash
./real/build/safety_test
./real/build/plan_test real/tasks/planning/field_map_official.yaml
./real/build/mission_test real/configs/main.yaml
./real/build/eskf_test real/configs/main.yaml
./real/build/vision_test real/configs/main.yaml
./real/build/marker_landing_test
./real/build/runtime_test real/configs/main.yaml
```

`drone` 是保留的硬件诊断程序：图像/视频的 ArUco 位姿估计与 `--serial` 原始串口打印。

OpenVINS 源码位于 `tasks/vio/open_vins/`，上游固定版本为 `69488123ed9362dd44b6f28e7f4680abbff1442b`。保留原 GPL-3.0 许可证和算法源码，配置解析器增加内存输入。启用 VIO 时由本项目直接构建，独立的数据集文件未纳入主仓库。

## 配置

- `tasks/planning/field_map_official.yaml`：2027 场地地图（障碍、禁区、装甲目标、机库、地形三角面）。
- `configs/main.yaml`：**同一颗单目彩色相机**的内参、畸变、`T_body_from_camera`、`T_imu_from_camera`；实机必须重新标定。
- `tasks/vio/calibration/mono/`：单目 OpenVINS 模板配置；实机用 Kalibr 结果替换。

路径默认相对仓库根目录；实机可改为绝对路径。

## 接口约定

- 时间：`double` 秒，单调时钟；IMU、相机、ToF 样本必须同源。
- 坐标系：`map` 为 ENU（原点场地中心，+x 指向蓝方）；机体 FLU；相机光学系 OpenCV。
- `OdometrySample::body_linear_velocity` / `body_angular_velocity` 在机体系，与 `nav_msgs/Odometry` 一致。
- 姿态四元数 `orientation` 表示 `map <- body`。
- 视觉 `ArmorDetection::map_rotation` 的 +x 轴是装甲朝外法向（含倾角）。
- 相机-机体系只用 `main.yaml` 的 `T_body_from_camera`；装甲模块的 `cam_xyz/cam_pitch` 会被运行时覆盖。VIO 的 `T_imu_from_camera` 缺失时按 IMU=body 处理，实机必须补标定。
- 所有模块不阻塞、不开线程；调度、同步和通信由宿主层完成。

## 实机前必须完成

- 标定同一颗单目彩色相机：内参/畸变、`T_imu_from_camera`、`T_body_from_camera`；固定斜下视安装角度必须实测。
- 在降落平台放置已知尺寸的 ArUco/AprilTag，测量 `landing_marker_side_m`、`landing_marker_id`、`landing_marker_offset_m`，并确认降落末段仍能看到标记。
- 装甲识别关闭深度引导（没有深度）；YOLO 的颜色/类别和 `enemy_color` 按实机重新验证。
- 替换 `configs/main.yaml` 中的质量、推力上限、速度/加速度/刹车限制。
- 接入飞控后验证：offboard 心跳、解锁/上锁确认、失控保护、低电量与遥控接管。
- 实机通信、裁判协议、机库/充换电、图传均不在本目录范围内。

## 许可

`runtime/`、`vision/`、`tasks/localization/`、`planning/`、`control/` 等项目代码沿用根目录 MIT。第三方模型、OpenVINS、场地 CAD 的授权保持原状。
