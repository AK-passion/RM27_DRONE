# RM27 DRONE

无人机实机上位机工程，使用 C++17，不依赖 ROS 2 和 Gazebo。通过 USB 相机采集图像，通过 UART 接收飞控状态，按 ArUco 或固定机库装甲板的相对位姿生成五次多项式轨迹。

## 项目结构

```text
real/
├── src/             相机、串口、ArUco 观测及两个跟随入口
├── io/
│   ├── camera/      USB 相机采集、标定参数读取
│   └── serial/      UART 通信、飞控状态与指令打包
├── tasks/
│   ├── vio/         保留的第三方 OpenVINS 源码，不参与构建
│   ├── armor/       装甲板检测（传统 CV 或 YOLO）及位姿解算
│   ├── aruco/       ArUco 识别及相对位姿解算
│   ├── planning/    滚动规划、五次多项式轨迹生成与采样
│   └── strike/      独立编译的旧离线模块，未接入跟随程序
├── tools/           配置、日志、队列、视觉观测与可视化
├── calibration/     标定图像采集与离线标定
├── configs/         main.yaml 和 calibration.yaml
├── assets/          模型权重与许可
└── CMakeLists.txt
```

`traj_test` 独立执行标记追踪和轨迹规划。Linux 实时模式默认收发串口，有效跟踪且规划成功时自动置位 Control，否则只发 Alive。详见 [跟随测试](real/README.md)。

## 编译

Ubuntu 22.04 / 24.04，安装依赖：

```bash
sudo apt install build-essential cmake libeigen3-dev libyaml-cpp-dev libopencv-dev libopencv-contrib-dev
```

在仓库根目录执行：

```bash
cmake -S real -B real/build -DCMAKE_BUILD_TYPE=Release \
  -DRM_ENABLE_OPENVINO=OFF
cmake --build real/build --parallel 1
```

- `RM_ENABLE_OPENVINO=ON`：可选 YOLO 后端，需要安装 OpenVINO C++ Runtime。
- 开发板内存有限，建议单线程编译。

## 运行

以下命令均相对于仓库根目录。

```bash
# ArUco 实时跟随，Linux 下自动打开串口
./real/build/traj_test
```

串口联调程序 `serial_test` 显示状态并发送 Alive 包，Control 保持为 0。

## 相机测试

停止其他占用相机的程序。独立构建并从仓库根目录运行，不需要飞控：

```bash
cmake -S real -B real/build -DRM_ENABLE_OPENVINO=OFF
cmake --build real/build --target camera_test --parallel 1
timeout 30s ./real/build/camera_test --width=640 --height=480
```

分辨率是示例；若配置已填写正确尺寸，可省略宽高参数。终端会显示实际图像尺寸、通道、消费帧率及最大帧间隔，10 秒后保存最新一张未去畸变的图像（已按 `camera.rotation_deg` 旋转）至 `real/assets/record/camera_test.png`。再次测试会覆盖这张快照；可用 `--output=其他路径.png` 保留旧图。可用 `--device=/dev/videoN` 指定相机节点。若读帧一直阻塞，外部 timeout 可防止无限等待。

## 相机内参标定

采集与离线标定共用 `real/configs/calibration.yaml`。棋盘格为 10×7 个方格，配置填写 9 列、6 行内角点。当前单格实测边长为 22 mm。更换标定板或调整显示比例后，请重新测量并更新 `board.square_size_mm`。

在仓库根目录运行以下命令。预览需要下节的 Foxglove SDK。

```bash
cmake -S real -B real/build -DRM_ENABLE_OPENVINO=OFF \
  -DRM_ENABLE_FOXGLOVE=ON -DCMAKE_PREFIX_PATH="$HOME/foxglove-sdk/foxglove"
cmake --build real/build --target capture calibrate_camera --parallel 1
cd real/build
./capture
./calibrate_camera --oriented=true
```

采图前停止其它占用相机的程序。默认请求 MJPG 1280×960、30 fps，不匹配时退出。标定预览单独由 `preview` 控制，连接 `ws://<板端IP>:8765`，在 Image 面板选择 `/camera/image`。预览目标由 `preview_fps` 指定，默认 20 FPS，确认棋盘四边都有留白并保持静止后按回车。仅检测到全部内角点时保存无绘制的转正 PNG，输入 q 回车退出。默认目录 `real/calibration/images` 必须为空或尚未创建。

采集 15–25 张，覆盖中央和边缘并改变距离和倾角。至少需要 10 张有效图。使用未经转正的原始图片时省略 `--oriented=true`。标定输出重投影误差、内参、畸变和分辨率，不自动改写 `main.yaml`。运行时应使用与标定一致的图像方向、分辨率和焦距。

## 局域网调试（Foxglove）

`traj_test` 的 3D 固定和显示参考系均选 `enu`（东、北、上），原点跟随机体。白板为码，绿点为期望位置，青线为规划轨迹。丢码或图像超过 200 ms 时以灰色无坐标轴模型提示过期，距最后有效帧超过 500 ms 后移除。无有效飞控姿态时清空场景。图像和 `/metrics` 保留 FRD，规划和串口仍用 NED。

使用官方 C++ SDK，不需要 ROS 或 Python 网页服务。香橙派 ARM64 下载并解压 SDK：

```bash
mkdir -p "$HOME/foxglove-sdk"
curl -fL 'https://github.com/foxglove/foxglove-sdk/releases/download/sdk%2Fv0.24.0/foxglove-v0.24.0-cpp-aarch64-unknown-linux-gnu.zip' -o /tmp/foxglove-sdk.zip
unzip -o /tmp/foxglove-sdk.zip -d "$HOME/foxglove-sdk"
cmake -S real -B real/build -DRM_ENABLE_OPENVINO=OFF \
  -DRM_ENABLE_FOXGLOVE=ON -DCMAKE_PREFIX_PATH="$HOME/foxglove-sdk/foxglove"
cmake --build real/build --target traj_test camera_test serial_test armor_test aruco_test --parallel 1
```

将 `real/configs/main.yaml` 中的 `debug` 改为 `true`，运行现有程序即可启动调试服务。例如：

```bash
./real/build/camera_test --width=640 --height=480 --seconds=120
# 或运行 ArUco 跟随程序，标定后可能发送有效指令
./real/build/traj_test
```

电脑打开 [Foxglove](https://foxglove.dev/)，选择 Foxglove WebSocket，连接 `ws://开发板IP:8765`。

| 面板 | Topic |
|---|---|
| Image | `/camera/image` |
| Raw Messages / Plot | `/metrics`（数值、定位有效性、位置和速度） |
| Raw Messages / Plot | `/system`（CPU、内存、温度、JPEG 编码耗时与图像带宽） |
| 3D | `/vision/scene`（`traj_test` 和 `armor_test` 选 `enu`，其他视觉测试选 `body`） |

系统监控每秒独立采样一次；系统 CPU 为全部核心的总占用比例（0–100%），进程 CPU 以单核 100% 为基准（可超过 100%）。内存使用 MiB，温度单位为 ℃。图像带宽仅统计 JPEG 有效载荷，不包含网络协议开销；无法读取的指标不发送。

默认图像预览上限为 2 FPS，数值通常为 4 Hz。两个跟随入口单独调度预览，目标为 20 FPS，实际帧率受识别和传输速度影响。没有客户端时不编码图像。
Foxglove 仅提供只读诊断。
一次只运行一个采集程序；服务监听 8765，只在可信局域网使用。
两个跟随程序优先读取 `traj_test.preview`，未配置时使用 `debug`。无需 SDK 时可用 `RM_ENABLE_FOXGLOVE=OFF` 构建。
当前 SDK 接入仍需香橙派编译及实际连接验证。

## 固定机库装甲板引导

**Linux 上的 `armor_test` 会直接打开相机和串口，目标与反馈有效且规划成功时自动发送控制指令。** 同一时间只运行一个引导程序。独立的 `aruco_test` 仍仅作视觉观测，不打开串口。

```bash
cmake --build real/build --target armor_test --parallel 1
```

入口为 `./real/build/armor_test`。先在电机断电的台架核对灯条颜色、尺寸和坐标方向。程序按 `vision.enemy_color` 筛选灯条，用大小板灯条中心间距和灯条长度解算位姿。仅在画面内有唯一候选且解算通过时引导。装甲板没有唯一 ID，应确保画面内没有其他同色同形灯条。

两个引导入口共用 `traj_test.standoff_m` 和 `traj_test.preview`。机头朝向标志中心，机体目标位于板面外法线方向 0.30 m。Foxglove 订阅 `/camera/image` 和 `/vision/scene`，3D 固定和显示参考系均选 `enu`。

## 配置

统一使用 [real/configs/main.yaml](real/configs/main.yaml)。

| 配置段 | 内容 |
|---|---|
| `camera` | 设备、分辨率、图像旋转、内参、畸变和安装外参 |
| `serial` | UART 设备与波特率 |
| `planning` | 轨迹速度、加速度、加加速度与航向约束 |
| `traj_test` | 跟随距离与 Foxglove 预览开关 |
| `vision` | 传统 CV / YOLO 后端、颜色及视觉标记参数 |

相机使用 pinhole/radtan，内参和畸变必须根据实际设备标定。倒置相机的图像先旋转 180°。所有机体系均使用 FRD（前、右、下），相机光学系为右、下、前，飞控速度和位置使用 NED。主机收包时间与飞控采样时间的时钟起点不同。

## 来源与许可

本项目自有代码采用根目录 [MIT 许可证](LICENSE)。OpenVINS 源码位于 `real/tasks/vio/open_vins/`，基于上游提交 `69488123ed9362dd44b6f28e7f4680abbff1442b`，保留原有 [GPL-3.0 许可证](real/tasks/vio/open_vins/LICENSE) 与版权声明。模型来源与独立许可见 [assets/SOURCE.md](real/assets/SOURCE.md) 和 [sim_armor/SOURCE.md](real/assets/sim_armor/SOURCE.md)。

当前代码尚需 Linux 编译验证、实际标定及板端联调。
