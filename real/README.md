# ArUco 跟随和轨迹测试

从仓库根目录构建。需要 C++17、Eigen3、yaml-cpp 和带 ArUco 的 OpenCV 4。相机采集、标定和 Foxglove 调试步骤见[项目说明](../README.md)。

```bash
cmake -S real -B real/build -DCMAKE_BUILD_TYPE=Release -DRM_ENABLE_OPENVINO=OFF
cmake --build real/build --target traj_test --parallel 1
./real/build/traj_test
```

在 `real/build` 目录运行 `./traj_test` 或 `./armor_test`。两个入口默认从可执行文件的上一级目录读取 `configs/main.yaml`，也可以传入配置文件路径，例如 `./traj_test /path/to/main.yaml`。启动时只读一次配置，相机、串口、视觉、规划和预览共用这份参数。

**Linux 下两个跟随程序都会打开串口。** 只想查看 ArUco 位姿时，使用不打开串口的 `aruco_test`。非 Linux 构建的跟随入口只输出参考值，按静止、水平朝北、NED z 为 0 处理。

## 跟随程序的代码入口

两个入口各自管理视觉线程、50 Hz 控制循环和退出收尾。阅读时可以从下表第一行往下跟。

| 环节 | 代码位置 | 职责 |
|---|---|---|
| 获取观测 | `src/traj_test.cpp` 或 `src/armor_test.cpp` | 分别调用 `aruco::Detector` 或 `armor::Detector` 和 `armor::Solver` |
| 传递观测 | `tools/vision_types.hpp` | 视觉线程提交每帧结果。同轮收到无效帧和有效帧时，本轮撤销控制，下一轮可重新使用最新有效观测 |
| 获取反馈 | `io/serial/serial.cpp` | `Serial::state()` 返回 `io::FlightState`，包含 FRD 到 NED 的姿态及 NED 速度和 z |
| 固定标志跟踪 | tasks/tracking/tracker.cpp | 以图像时刻的姿态转换观测，位置 KF、法线 EMA，补偿到控制时刻 |
| 跟随终点 | `src/traj_test.cpp` 和 `src/armor_test.cpp` | 由两个跟随入口构造终点，丢失目标时入口调用 `planner.reset()` |
| 规划与采样 | `tasks/planning/planner.cpp` | `update()` 检查时效并滚动规划，`sample()` 返回可选的 `planning::MotionReference` |
| 发送 | `io/serial/serial.cpp` | `send_reference()` 打包并记录发送值，空参考只发 Alive。退出时 `send_shutdown()` 发全零标志 |
| 预览 | `tools/visual_debug.cpp` | 独立线程消费图像和轨迹快照，绘制预览并发布到 Foxglove |

## 坐标和目标

- 所有机体系均采用 FRD。相机画面先旋转 180°，再用 `camera.T_body_from_camera` 把光学系（右、下、前）转换成 FRD。光心在机体前 5 cm、下 1 cm，镜头下俯 15°。
- ArUco 默认字典为 DICT_4X4_50，ID 为 0，黑色外框边长为 0.10 m。跟随程序只接受唯一匹配，并检查距离、重投影误差和标记正面朝向。
- `aruco_test` 独立观测使用 IPPE_SQUARE，质量筛选只检查距离和重投影误差。`traj_test` 使用 ITERATIVE，两者对同一帧的验收结果可能不同。
- 两个跟随入口分别用 ArUco 和固定机库装甲板生成 FRD 观测。机体目标是标志中心沿板面外法线偏移 `traj_test.standoff_m`，默认 0.30 m。航向指向标志中心。

## 滚动规划接口

`planner.update(goal, state, now, tick)` 接收外部构造的 `planning::MotionState`。每次重规划以当前机体为原点，`goal.position` 是 NED 剩余位移（m），固定目的地需要随飞机运动更新剩余位移。`state.z` 应对齐到当前时刻。终点速度（m/s）、加速度和航向角速度默认零，航向默认 0 rad（朝北），保持当前航向需显式设置 `goal.yaw = state.yaw`。

轨迹时长以外的采样保持端点值。若指定非零终点速度，调用方应安排下一段或显式撤销。无目标时调用 `reset()`，空参考经串口发送时清除 Control。零终速只约束轨迹末端，不保证物理定点悬停。

## 视觉时间补偿

两个入口都读取 main.yaml 的 tracking 段。相机优先取 V4L2 单调时间戳，否则用出队时刻。camera_delay_ms 只减去已知的额外曝光延迟，默认 0，不能再填整段图像处理耗时。TimeSync 使用近期收包与采样时间差的中位数，包含未测量的通信延迟，无法代替硬同步。

Tracker 在飞控时间轴上插值姿态和速度积分位移。图像最多可比最新反馈新 20 ms，此时保持末姿态并按末速度推算平移。历史不足、反馈间隔超过 100 ms 或丢标时不跨断点延续滤波。KF 仅维护相对位置，独立于 traj_test 的归巢向量。每轮只消费最新观测，相同图像不重复更新，控制时刻的预测也不写回图像时刻的状态。

Foxglove 的 /metrics 中选择 metrics.raw_n_m 与 metrics.kf_n_m 对照同一图像时刻的北向测量与滤波值，东、下对应 e、d。kf_gain 是本帧测量权重，kf_age_ms 是控制计算时的观测年龄，kf_valid 表示跟踪输出有效。曲线取最近的控制快照，预览图像与快照异步发布。默认噪声参数尚未实测标定。

## Linux 串口联调

启动前核对分辨率、内参和畸变，确认目标距离处能看到完整黑框和白边。先在拆桨、禁止驱动电机的台架上核对坐标方向、反馈和超时处理。

```bash
./real/build/traj_test
```

默认发送全零运动目标、Alive=1、Control=0。目标、反馈和轨迹均有效时自动发送运动指令，无需额外参数。串口使用 115200 8N1，小端序，AK 帧头，CRC16 覆盖除末两字节外的全部字节。接收 29 字节，包含飞控采样时间 ns、NED 速度、z、FRD 到 NED 四元数 wxyz 和 px4_flags。发送 15 字节，包含 NED vx、vy、绝对 z、yaw、omega 及 orgpi_flags。速度和位置比例 1000，航向、航向角速度及四元数比例 10000。详见 [AK 下行控制帧](io/serial/AK_TX.md)。

控制循环目标为 50 Hz，每约 100 ms 重规划。图像超过 150 ms、反馈超过 100 ms、两者相差超过 100 ms、丢码、姿态或规划无效时清除 Control。正常退出时尝试发送全部标志清零的末帧。电控须独立处理失联、执行许可和指令失效。清除 Control 本身不保证飞机悬停。

独立识别模块保留。第三方 OpenVINS 源码保留在 `tasks/vio/open_vins`，不参与项目构建。

## 相机时间戳

Linux 上 `io::Camera` 直接使用 V4L2 mmap 采集，优先取
`V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC` 缓冲时间戳；驱动不提供单调时间戳或非 Linux
平台退回 `steady_clock::now()`。`try_read_frame()` 默认立即返回。跟随程序的视觉线程最多等待 10 ms，有帧即唤醒。主控制循环独立采样发送。
