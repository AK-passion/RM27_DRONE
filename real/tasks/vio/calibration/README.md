# OpenVINS 单目实机配置

`mono/` 是唯一的 VIO 模板：实机只有一颗彩色单目相机，同一路图像用于 VIO 和装甲识别。
实机必须用本机 Kalibr 标定结果替换以下内容：

- `kalibr_imu_chain.yaml`：IMU 噪声、随机游走、`T_imu_cam` 不能照搬。
- `kalibr_imucam_chain.yaml`：相机内参、畸变、`T_cam_imu`、时间偏移。
- `estimator_config.yaml`：相机分辨率、话题名、初始化、特征跟踪和输出选项。

标定顺序建议：

1. 相机内参和畸变（Kalibr `--bag`，固定焦距/主点是否放开要记录）。
2. 相机-IMU 外参与时间偏移（Kalibr `camera-imu`，至少覆盖三个轴旋转）。
3. 深度相机到彩色相机、相机到机体系（`real/configs/main.yaml` 的 `T_body_from_camera`）。
4. 用实际起飞/悬停/平移/旋转数据回放，检查 VIO 与 ESKF 对齐、尺度、漂移和 ToF 高度。

`real/configs/main.yaml` 的 `openvins_config` 指向本目录配置。
