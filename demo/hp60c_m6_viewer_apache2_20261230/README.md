# HP60C + MicroPivot-M6 视觉与 USB 主机程序

本目录是从 RK3576 板端当前运行目录整理出的 Apache-2.0 发布副本。它包含 HP60C RGB/深度采集、四类 PCB 元件检测、ToF/RGB 距离融合、MicroPivot-M6 USB Host 通信、浏览器仪表盘和离线测试。

## 发布边界

- 目录中的第一方程序、网页、脚本、测试和示例配置采用 Apache-2.0。
- `model/pcb_yolo11n_rk3576_i8.rknn` 是已经转换好的 RK3576 INT8 模型，类别顺序在 `model/pcb_labels.txt`。`model/npu_aux/` 中只放可选的已转换 RKNN 辅助模型。没有提供训练数据、训练权重、ONNX 文件和训练流程。
- MiDaS 和 EfficientTAM 的辅助源码仍保留接口以兼容现有主程序，默认关闭。对应的第三方训练环境和原始模型不包含在本包中。
- HP60C 厂商 SDK、加密相机配置、RKNN C API 头文件和动态库没有随包发布。它们需要从对应厂商取得并按 `vendor/README.md` 放置。

## 目录

- `hp60c_live_view.py` 采集、YOLO、ToF/RGB 测距和画面显示
- `hp60c_sdk_bridge.cpp` HP60C SDK 桥接程序
- `yolo11_rknn_worker.cpp` RKNN 推理进程，`yolo11/` 保存后处理源码和第三方许可证
- `m6_app.py` M6 USB Host 状态服务和 Web API
- `web/m6_dashboard.html` 浏览器控制界面
- `model/` 转换后的模型、类别、尺寸和 PCB 参考图
- `config/m6_app.json` 脱敏示例配置，默认禁止运动执行
- `tools/` 安装、串口模拟、检查和离线测试工具

## 依赖

板端使用 Ubuntu 24.04 ARM64。安装系统依赖：

```bash
sudo apt update
sudo apt install build-essential python3-opencv python3-numpy pkg-config libopencv-dev v4l-utils
```

然后将厂商文件放入以下位置：

```text
vendor/include/
vendor/aarch64-linux-gnu/
vendor/configurationfiles/
```

至少需要 HP60C SDK 的公共头文件、`libAngstrongCameraSdk.so` 及其依赖。RKNN worker 还需要 RKNN C API 头文件和 `librknnrt.so`。

## 编译

```bash
cd hp60c_m6_viewer_apache2_20261230
make
python3 -m py_compile *.py tools/*.py
```

没有安装厂商 SDK 时，Python 离线检查仍可运行，C++ 编译会在缺少头文件或动态库处停止。

## 运行相机预览

确认 SDK 配置文件已放入 `vendor/configurationfiles/`，然后：

```bash
./run_board.sh
```

也可以明确控制检测路：

```bash
./run_pcb.sh --yolo-rgb on --yolo-depth off --depth-fusion on
./run_pcb.sh --yolo-rgb off --yolo-depth off
```

MiDaS 和 EfficientTAM 默认关闭。只有在另行准备相应运行环境和模型后，才使用 `--midas on` 或 `--tracker efficienttam`。

## M6 浏览器服务

先编辑 `config/m6_app.json`，填写实际串口发现参数、手眼标定矩阵和工位参数。公开配置中的运动执行开关是关闭的。确认机械臂、净空、限位和急停条件后，再将 `motion.execution_enabled` 改为 `true`。

手动启动：

```bash
./run_m6_app.sh --config config/m6_app.json
```

浏览器打开 `http://127.0.0.1:8765/`。开机自启安装：

```bash
sudo HP60C_DESKTOP_USER=$(id -un) tools/install_m6_service.sh
```

服务会等待相机、M6 USB 和显示环境恢复，不会因为设备暂时缺失而主动退出。

## 配置要点

- `serial.device` 为 `null` 时使用 USB 接口发现。
- `calibration.T_flange_camera_mm` 必须替换为实测手眼矩阵。示例矩阵只用于离线演示。
- `camera_to_end_distance_mm` 是相机光心到法兰的距离，不能替代完整手眼标定。
- `viewer_args` 默认采用 RGB YOLO、ToF 优先、RGB 距离回退和 0.9 置信度阈值。
- `home_q_deg`、工位 station、tool_rev 和 zone_rev 需要按实际 M6 固件配置填写。

## 安全

发布配置默认不执行机械运动。首次接入真实机械臂时先保持 `execution_enabled=false`，只查看状态和规划结果。完成限位、净空、手眼矩阵和急停验证后，再单独启用执行。

## 许可证

第一方内容使用 Apache License 2.0，版权声明为：

```text
Copyright (c) 2026 Yanan Li 913842972@qq.com
```

完整许可证见 `LICENSE`。`yolo11/LICENSE` 记录了随附后处理源码的原始第三方许可证。
