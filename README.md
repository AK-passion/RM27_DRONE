# RM27 DRONE

无人机实机上位机工程，使用 C++17，不依赖 ROS 2 和 Gazebo。通过 USB 相机采集图像，通过 UART 接收飞控数据，使用 OpenVINS 进行视觉惯性定位。

## 项目结构

```text
real/
├── src/             主程序、串口测试、VIO 测试
├── io/
│   ├── camera/      USB 相机采集
│   └── serial/      UART 通信与数据队列
├── tasks/
│   ├── vio/         OpenVINS 源码与适配接口
│   ├── vision/      传统 CV、YOLO 检测及 PnP 解算
│   ├── localization/ ArUco / AprilTag 相对位姿观测
│   ├── planning/    Minimum Snap 数学轨迹生成
│   └── mission/     任务状态机
├── tools/           标定参数读取、队列、CRC 等公共工具
├── configs/         main.yaml
├── assets/          模型权重与许可
└── CMakeLists.txt
```

目前主程序具备诊断、标记位姿估计及地面任务流程检查功能。轨迹生成模块独立构建，尚未接入实机飞行控制；地面任务模式不发送飞行指令。

## 编译

Ubuntu 22.04 / 24.04，安装依赖：

```bash
sudo apt install build-essential cmake libeigen3-dev libyaml-cpp-dev libopencv-dev libopencv-contrib-dev libboost-dev libboost-system-dev libboost-filesystem-dev libboost-thread-dev libboost-date-time-dev libceres-dev
```

在仓库根目录执行：

```bash
cmake -S real -B real/build -DCMAKE_BUILD_TYPE=Release \
  -DRM_ENABLE_OPENVINO=OFF -DRM_ENABLE_VIO=ON
cmake --build real/build --parallel 1
```

- `RM_ENABLE_VIO=ON`：构建 OpenVINS 与 VIO 测试程序。
- `RM_ENABLE_OPENVINO=ON`：可选 YOLO 后端，需要安装 OpenVINO C++ Runtime。
- 开发板内存有限，建议单线程编译。

## 运行

以下命令均相对于仓库根目录。

```bash
# VIO 数据采集与轨迹记录
./real/build/vio_test real/configs/main.yaml

# 只接收并显示 IMU 数据
./real/build/drone --imu real/configs/main.yaml

# 视觉标记相对位姿诊断
./real/build/drone --locate-hangar real/configs/main.yaml

# 检查任务配置
./real/build/drone --check-hangar-task real/configs/main.yaml
```

VIO CSV 默认保存在 `real/assets/record/`，文件名为 `vio_年月日_时分秒.csv`（设备本地时间，同名时追加序号）。传入第二个参数可指定其他路径。

串口联调程序 `serial_test` 会发送循环测试数据，应在拆桨、飞控禁止执行运动指令的台架环境使用。

## 相机测试

停止其他占用相机的程序。独立构建并从仓库根目录运行，不需要 VIO 或飞控：

```bash
cmake -S real -B real/build -DRM_ENABLE_VIO=OFF -DRM_ENABLE_OPENVINO=OFF
cmake --build real/build --target camera_test --parallel 1
timeout 30s ./real/build/camera_test --width=640 --height=480
```

分辨率是示例；若配置已填写正确尺寸，可省略宽高参数。终端会显示实际图像尺寸、通道、消费帧率及最大帧间隔，10 秒后保存最新一张未去畸变的图像（已按 `camera.rotation_deg` 旋转）至 `real/assets/record/camera_test.png`。再次测试会覆盖这张快照；可用 `--output=其他路径.png` 保留旧图。可用 `--device=/dev/videoN` 指定相机节点。若读帧一直阻塞，外部 timeout 可防止无限等待。

## 相机内参标定

参考 `sp_vision` 的对称圆点板流程。先在 `main.yaml` 的 `calibration` 段填写实际横向/纵向圆点数和相邻圆心距（mm）。用同一相机、同一分辨率和焦距采集 15–25 张原始图片，覆盖画面中央和边缘，并改变距离与倾角。程序至少需要 10 张识别成功的图片。

```bash
cmake -S real -B real/build
cmake --build real/build --target capture calibrate_camera --parallel 1

# 示例采集分辨率，换成你实际准备用的尺寸；按回车采图，输入 q 退出。
./real/build/capture --width=640 --height=480
./real/build/calibrate_camera real/calibration/images --oriented=true
```

采图时先停止其它占用 USB 相机的程序。`capture` 只保存识别到圆点板的帧，并已按运行时方向旋转。若用其它方式采图，原始图片默认按 `camera.rotation_deg` 旋转；如果输入已经按运行时方向旋转过，追加 `--oriented=true`。终端输出每张图的重投影误差和可复制到 `camera:` 下的内参、四参数畸变与分辨率。不会自动改写配置，也不会读取 IMU 或求相机–IMU 外参。

## 局域网调试

先在 `real/configs/main.yaml` 中把 `debug: false` 改为 `debug: true`。开发板与电脑连接同一局域网，在开发板上分别开启两个终端，从仓库根目录执行：

```bash
# 终端 1：只读网页服务
python3 real/debug/server.py

# 终端 2：启用 VIO 调试快照
./real/build/vio_test real/configs/main.yaml
```

电脑浏览器打开 `http://开发板IP:8080`。相机测试也支持同一个网页：
`./real/build/camera_test --width=640 --height=480 --seconds=120`，
页面将自动切换为大图预览及相机统计；没有位姿的程序不会显示三维轨迹。
串口台架测试 `serial_test` 开启 debug 时显示已收到的 IMU 数值和包数，不接入图像或位姿。
地面任务诊断模式同样支持
`./real/build/drone --ground-mission real/configs/main.yaml`。
一次只运行一个采集程序，避免争用相机、串口及快照文件。网页只读取快照，
不发送控制指令；仅在可信局域网使用，不向互联网开放端口。调试快照放在 RAM 中，
`debug: false` 或未配置时不输出快照。网页服务仍需单独启动。浏览器从打开时开始累计轨迹；完整 VIO 记录仍保存在 CSV。

## 配置

统一使用 [real/configs/main.yaml](real/configs/main.yaml)。

| 配置段 | 内容 |
|---|---|
| `camera` | 设备、分辨率、图像旋转、内参、畸变和安装外参 |
| `serial` | UART 设备与波特率 |
| `vio` | OpenVINS 估计器、相机与 IMU 标定 |
| `vision` | 传统 CV / YOLO 后端、颜色及视觉标记参数 |
| `hangar_task` | 机库标记位姿及任务参数 |

相机模型统一使用 pinhole/radtan。内参、畸变和相机–IMU 外参必须根据实际设备标定，倒置相机按配置旋转后应与标定图像方向一致。配置中的占位值必须按实测填写。

相机与 IMU 时间戳使用单调时钟；机体系约定为 FLU（前、左、上），相机为 OpenCV 光学系。飞控回传坐标定义及时间同步仍需实际联调确认。单目 VIO 存在漂移，不能假设长期绝对定位准确。

## 来源与许可

本项目自有代码采用根目录 [MIT 许可证](LICENSE)。OpenVINS 源码位于 `real/tasks/vio/open_vins/`，基于上游提交 `69488123ed9362dd44b6f28e7f4680abbff1442b`，保留原有 [GPL-3.0 许可证](real/tasks/vio/open_vins/LICENSE) 与版权声明。模型来源与独立许可见 [assets/SOURCE.md](real/assets/SOURCE.md) 和 [sim_armor/SOURCE.md](real/assets/sim_armor/SOURCE.md)。

当前代码尚需 Linux 编译验证、实际标定及板端联调。
