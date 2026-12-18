# ArUco 跟随和轨迹测试

从仓库根目录构建。需要 C++17、Eigen3、yaml-cpp 和带 ArUco 的 OpenCV 4。相机采集、标定和 Foxglove 调试步骤见[项目说明](../README.md)。

```bash
cmake -S real -B real/build -DCMAKE_BUILD_TYPE=Release -DRM_ENABLE_OPENVINO=OFF
cmake --build real/build --target traj_test --parallel 1
./real/build/traj_test
```

从 `real/build` 目录可直接运行 `./traj_test`。程序依次在可执行文件上一级目录、可执行文件目录、当前目录及其 `real` 子目录中查找 `configs/main.yaml`，启动时打印路径。也可以显式指定 `./traj_test /path/to/main.yaml`。

Linux 实时模式默认打开串口，CSV 中的预览使用最近一次飞控反馈和规划结果。未标定时只发送 Alive，标定后有效跟踪可自动置位 Control。非 Linux 平台和视频回放只做预览，假定机体静止、水平朝北，初始 NED z 为 0。使用 `--video 文件路径` 可回放已按标定方向旋转的视频，分辨率须与配置一致。回放不打开串口。

## 坐标和目标

- 所有机体系均采用 FRD。相机画面先旋转 180°，再用 `camera.T_body_from_camera` 把光学系（右、下、前）转换成 FRD。光心在机体前 5 cm、下 1 cm，镜头下俯 15°。
- `vision` 使用 DICT_4X4_50、ID 0、黑框边长 0.12 m。画面内必须有唯一匹配，距离和重投影误差须通过配置门限。
- 机体原点的目标为码中心沿码面外法线偏移 `traj_test.standoff_m`，默认 0.30 m。航向指向码中心。程序启动时按水平机体、竖直码面检查四角是否在视野内，提示只用于排查几何问题。

## Linux 串口联调

默认配置含占位内参，禁止直接用于飞行。用实测分辨率、内参和畸变替换后，确认目标距离处能看到完整黑框和白边，再将 `traj_test.intrinsics_calibrated` 设为 `true`。先在拆桨、禁止驱动电机的台架上核对坐标方向、反馈和超时处理。

```bash
./real/build/traj_test
```

启动时读取标定开关。未标定时发送全零运动目标、Alive=1、Control=0。标定后，目标、反馈和轨迹均有效时自动发送运动指令，无需额外参数。串口使用 115200 8N1，小端序，AK 帧头，CRC16 覆盖除末两字节外的全部字节。接收 29 字节，包含飞控采样时间 ns、NED 速度、z、FRD 到 NED 四元数 wxyz 和 px4_flags。发送 13 字节，包含 NED vx、vy、绝对 z、yaw 及 orgpi_flags。速度和位置比例 1000，航向及四元数比例 10000。

控制循环目标为 50 Hz，每约 100 ms 重规划。按主机收包时间近似匹配反馈，图像超过 150 ms、反馈超过 100 ms、两者相差超过 100 ms、丢码、姿态或规划无效时清除 Control。正常退出时尝试发送全部标志清零的末帧。电控须独立处理失联、执行许可和指令失效。清除 Control 本身不保证飞机悬停。

任务干跑和独立识别模块保留。旧终端任务算法只输出离线速度参考，不连接串口。第三方 OpenVINS 源码保留在 `tasks/vio/open_vins`，不参与项目构建。

## 相机时间戳

Linux 上 `io::Camera` 直接使用 V4L2 mmap 采集，优先取
`V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC` 缓冲时间戳；驱动不提供单调时间戳或非 Linux
平台退回 `steady_clock::now()`。`try_read_frame()` 可用于后续 50 Hz 控制循环。
