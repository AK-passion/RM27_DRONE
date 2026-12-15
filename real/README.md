# real/ — 单目 VIO + M1 悬停固定靶打击

当前工程是 Linux 实机诊断/打击工程。第一版打击（M1）只做：

```text
悬停 → 确认目标 → 飞到待机点 → 沿装甲法向终端接近 → 撞击/超时 → 后退 → 悬停
```

起飞、巡航、返航、降落不包含在 M1 中；目标为固定装甲板，使用 VIO 局部系。

## 依赖与构建

- Eigen3、yaml-cpp、OpenCV 4
- OpenVINO（YOLO 后端，可选；传统灯条后端不需要）
- OpenVINS（`RM_ENABLE_VIO=ON` 时需要 Boost/Ceres）

```bash
cmake -S real -B real/build -DCMAKE_BUILD_TYPE=Release \
  -DRM_ENABLE_VIO=ON -DRM_ENABLE_OPENVINO=ON
cmake --build real/build -j"$(nproc)"
```

不接 VIO 时可以只构建视觉/串口/打击核心和测试：

```bash
cmake -S real -B real/build -DRM_ENABLE_VIO=OFF -DRM_ENABLE_OPENVINO=OFF
cmake --build real/build -j"$(nproc)"
ctest --test-dir real/build --output-on-failure
```

## 配置

`configs/main.yaml`：

- `camera`：单目彩色相机内参、畸变、`T_body_from_camera`、`rotation_deg`。**当前是模板/临时值，飞行前必须用 `capture` + `calibrate_camera` 重标定。**
- `vio`：单目 OpenVINS。
- `serial`：设备、波特率、`protocol_version: 2`。
- `strike`：M1 待机距离、速度、撞击阈值、超时、后退距离，以及目标跟踪参数。

## 运行 M1

要求：

- Linux、`RM_ENABLE_VIO=ON`、相机与 IMU 已标定。
- 飞控使用 v2 串口协议（见下），并且**飞机已经悬停在空中**。
- 固定装甲靶位于相机视场、距离约 1.5–3 m。
- `main.yaml` 的 `strike` 参数已经按实机确认。

```bash
./real/build/drone --strike real/configs/main.yaml
```

程序等待飞控状态中的 `kAirborne` 和有效姿态后启动，随后：

1. 检测装甲，PnP 转到 VIO 局部系，连续 N 帧确认目标；
2. 飞到 `靶中心 + 法向 × standoff_m`；
3. 沿 `-法向` 接近，横向误差单独修正；
4. 距离阈值、IMU 比力突变或超时触发后退；
5. 后退 `egress_distance_m` 后打印 `Strike complete` 并保持零速度退出。

目标丢失、VIO 失效、飞控 fault 会中止攻击；Terminal 阶段目标丢失会直接 Abort。

## 串口 v2 接收帧

全部小端。v2 38 字节：

```text
'A','K' | version=2 | sequence u32 | sample_timestamp_ns u64 |
gyro 3×i16 | accel 3×i16 | quat w,x,y,z 4×i16 | status u8 | CRC16
```

比例：陀螺 500 LSB/(rad/s)，加速度 100 LSB/(m/s²)，四元数 10000 LSB/1；
CRC16 使用反射多项式 0x8408、初值 0xffff、无最终异或。发送帧仍是 13 字节
`AK + vx,vy,vz,yaw 4×i16 + request_flags u8 + CRC16`，不受接收版本影响。

主机用收包时间与 `sample_timestamp_ns` 估计时钟偏移，把 IMU 时间映射到 Linux
`CLOCK_MONOTONIC`，与 V4L2 相机缓冲时间戳对齐。飞控时间戳必须与 v2 布局一致。

## 相机时间戳

Linux 上 `io::Camera` 直接使用 V4L2 mmap 采集，优先取
`V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC` 缓冲时间戳；驱动不提供单调时间戳或非 Linux
平台退回 `steady_clock::now()`。`try_read_frame()` 可用于后续 50 Hz 控制循环。

## 测试

```bash
ctest --test-dir real/build --output-on-failure
```

当前可移植测试：

- `strike_test`：合成目标、VIO/FC 姿态，验证 TRACK/APPROACH/TERMINAL/EGRESS/DONE 和 Abort。
- `serial_protocol_test`：v1/v2 字节布局、CRC、分包/重同步、四元数校验。

## 已知限制（M1）

- 控制频率目前跟随相机帧率（约 30 Hz），尚未做独立 50 Hz 控制线程。
- 目标为固定靶；没有前哨站旋转预测/提前量。
- 没有起飞、返航、降落；没有裁判/机库链路。
- 撞击判定没有飞控接触位，只有 IMU 比力/距离/超时；需要实测阈值。
- VIO 局部系只做一次到飞控世界系的偏航对齐；长时漂移仍需墙码/装甲地标校正。
- 没有 ToF/气压计，高度依赖 VIO 尺度和视觉。
