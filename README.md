# MicroPivot M6

我想自己动手做一台**结构简单、能自动更换末端工具，易二次开发的桌面六轴机械臂**。

我希望它能根据任务需要自动更换工具，承担日常研发、测试和调试中的重复性工作，提高工作效率，比如接入 AI 大模型，给板子重启，完成一些插拔测试，外观检查，进行简单的贴片等。

目前，我们已完成快换接口和配套工具架的初版设计，设计了一个简易的吸盘末端，和夹爪末端，自动换头流程仍在调试中。
用泰山派3M 完成了一个简易的智能视觉识别与机械臂控制系统。

<img src="docs/images/temp4.jpg" alt="整机图片" width="420">
<img src="docs/images/temp8.jpg" alt="换刀架" width="420">


## 项目背景

我们报名参加了立创星火计划活动，活动于 2026 年 12 月 31 日截止。比较遗憾的是到目前为止，我们还没有完成全部功能。

为了督促自己持续推进项目，我们决定先公开现有成果，陆续完善机械结构、电路设计、MCU 和上位机代码。

## 当前进展

我们已完成机械臂的初版结构、电路和控制软件。现阶段优先验证简易贴片流程，完整流程尚未跑通。

| 模块 | 进展 |
| --- | --- |
| 六轴控制 | 已在未安装末端工具的状态下验证六轴联动、复位、指定点位运动和姿态保持。 |
| 视觉定位 | 已在泰山派上初步实现芯片识别和机械臂定位，仍需提高识别稳定性和标定精度。 |
| 末端工具 | 已完成吸盘夹爪的初版设计。 |
| 自动快换 | 仍需验证工具反复取放、机械锁紧和电气连接的可靠性。 |


## 系统架构

### 整机结构

每个关节采用独立的无刷电机和带 MCU 的驱动板。当前使用成品电机，后续换为自行设计关节电机和驱动板。

独立的 MCU 主控板通过 CAN 总线连接六个关节，负责接收上位机任务、协调运动、采集反馈和处理故障。各关节驱动板负责电机控制和位置保持。

摄像头，末端结构，末端更换架使用 usb2.0 和上位机通信。

<table>
  <tr>
    <td valign="top"><img src="docs/images/temp.png" alt="整机结构" width="480"></td>
    <td valign="top"><img src="docs/images/temp2.png" alt="机械臂软件" width="480"></td>
  </tr>
</table>

### 供电

整机电源从电源板的 DC 接口输入，分为两路。

- **关节供电**采用 XT30（2+2）接口。关节间通过四根线连接，其中两根为电源正负线，另外两根为 CAN 信号线 `CAN_H` 和 `CAN_L`。
- **摄像头供电**采用独立的 5 V 支路，经 J5 为末端工具供电。
- **末端供电**采用J6电机的 24V 电源输入，经 4pin POGOPIN 给末端供电，另外两根线为 USB2.0 的信号，连接到主控。

<img src="docs/images/temp1.png" alt="供电" width="900">

### 摄像头与末端接口

J5 关节和末端快换座各设有一个 4 针磁吸接口，分别用于连接摄像头等扩展模块和末端工具。两个接口均提供 USB 2.0 通信和供电，数据线直连上位机器。因数据线较多，在不影响摄像头大数据量传输的前提下，考虑使用 USB Hub 合并上行线缆。
<img src="docs/images/temp9.jpg" alt="摄像头接口" width="420">

目前末端快换的思路如下，实际测试比牢固，但还需更多测试验证稳定性：

<img src="docs/images/temp5.gif" alt="末端强度测试" width="640">
<img src="docs/images/temp6.jpg" alt="末端接口" width="420">

<img src="docs/images/M6-tool-change.gif" alt="末端动画" width="480">

上位机可将工具类型、长度和工作点偏移发送给主控，用于运动学解算。实测中磁吸接口偶有接触不良，仍需改进。

<img src="docs/images/temp3.png" alt="末端时别" width="800">

## 上位机部分

目前现状：

在RK3576板上实现了一套基于 HP60C深度相机 + YOLO11（NPU） + M6 六轴机械臂 的智能视觉识别与机械臂控制系统。主要功能如下：

### 一. 实时图像采集

获取并显示 RGB 彩色图像和 ToF 深度图像并且可以通过浏览器预览。

### 二. AI目标识别

使用 RKNN 和 NPU 加速 YOLO11，识别 PCB电路板和芯片（board1、board2、chip1、chip2）。

### 三. 检测目标的测距

优先使用 ToF测距，tof深度无效时（低于20cm时）根据 RGB 图像及元件实际尺寸估算距离，为了匹配不同的光照条件和场景使用了多种算法，具体涉及到的算法和作用如下：

- 场景1（边界清晰）：PnP 位姿估计，根据四个角点和真实尺寸求解三维位置与旋转角度。
- 场景2（PCB 边缘不完整）：纹理特征匹配，根据 PCB 参考图片匹配特征并恢复位姿。
- 场景3（芯片安装在 PCB 上）：PCB 平面测距，根据电路板所在平面及芯片厚度计算距离。
- 场景4（短时间边界模糊）：光流跟踪，使用 LK 光流、RANSAC 和单应矩阵跟踪已有几何特征。
- 场景5（部分边缘清晰）：双边测距，根据两条相对边缘之间的像素距离估算。
- 场景6（无法提取完整角点）：轮廓尺度测距，根据物体轮廓的长宽估算距离。
- 场景7（只有检测框）：检测框测距，根据 YOLO 检测框和实际尺寸估算距离范围。

辅助算法（默认关闭）：

- MiDaS 辅助深度估计：根据 RGB 图像生成相对深度，并利用 ToF 距离进行尺度校准，用于补充局部深度信息。默认关闭。
- EfficientTAM 辅助跟踪：在 YOLO 已识别目标后，利用连续 RGB 帧跟踪目标掩膜和位置，短时间检测丢失时维持目标区域并辅助测距，默认关闭。

### 四. 检测目标定位

计算检测目标中心、边缘轮廓、倾斜角度及三维坐标。

### 五. 坐标转换

根据手眼标定（机械臂和相机位置关系）和机械臂姿态，将相机坐标转换至机械臂基座坐标系。

### 六. 机械臂控制和自动追踪

根据功能四和功能五得到的坐标信息支持选择 chip1、chip2，通过机械臂的动态调整将目标移动至画面中心附近。

### 七. USB 通信

通过 USB 串口协议与 M6 主控交互，实时获取六轴状态和控制机械臂。

### 八. Web 可视化

可以通过浏览器（http://127.0.0.1:18765/）实时显示图像、识别结果、关节角度及控制按钮。

### 九. 自动启动

主程序开机自动运行。

### 十. 恢复机制

支持相机和机械臂掉线重连。

<img src="docs/images/whiteboard_exported_image.png" alt="上位机部分架构图" width="800">
<img src="docs/images/temp10.jpg" alt="程序执行图" width="800">

## 软件现状

因为时间限制，绝大部分代码与实际控制逻辑混杂，可读性较差，目前暂不建议作为学习参考。

**我们正在逐步人工重写代码**。

## 短期内计划

- [ ] 重写运动控制模块，完善复位、点位运动和姿态保持。
- [ ] 接入自己设计的双目摄像头，完成相机、机械臂和吸盘之间的坐标标定。
- [ ] 改进磁吸触点、线束固定、快换座和换头架。
- [ ] 改进吸盘和夹爪末端。
- [ ] 增加圆形屏幕末端机构。
- [ ] 完成芯片识别、吸取、定位、贴放和结果检查的全流程验证。

## 工程资料

仓库根目录包含机械结构、硬件资料、通信协议、MCU 控制代码、Flutter 上位机和视觉演示。主要目录如下。

```text
MicroPivot-M6/
├── GUI/                         Flutter 桌面调试台
│   ├── lib/                     界面、协议客户端和 MuJoCo 预览
│   ├── linux/                   Linux 桌面构建配置
│   └── test/                    Flutter 测试
├── MCUMain/                     MCU 控制、主机工具和数字孪生
│   ├── core/                    C 运动控制、规划、工具和工作区代码
│   ├── firmware/                Zephyr 固件、板级配置和固件打包脚本
│   ├── motor/                   电机和六轴控制库
│   ├── model/                   MuJoCo 模型、网格和几何参数
│   ├── config/                  复位姿态、工作区和桌面测试配置
│   ├── tests/                   C 和 Python 测试
│   ├── tools/                   辅助工具
│   └── docs/                    控制、标定和实机联调记录
├── protocol/                    上位机、主控和离线示例协议
│   ├── examples/                报文示例和离线检查脚本
│   └── *.schema.json            协议 Schema
├── demo/                        泰山派 RK3576 视觉识别与控制演示
├── step/                        机械臂、电机和末端工具 STEP 模型
├── hw/                          主控板、电机驱动板和电源板工程文件
├── docs/images/                 README 图片、架构图和快换演示
├── run_gui.sh                   构建并启动 Flutter 上位机
└── README.md                    项目说明
```

### 主要入口

| 目标 | 入口 |
| --- | --- |
| Flutter 上位机 | [`run_gui.sh`](run_gui.sh) · [`GUI/README.md`](GUI/README.md) |
| MCU 控制与数字孪生 | [`MCUMain/README.md`](MCUMain/README.md) |
| 固件、烧录和板级配置 | [`MCUMain/firmware/README.md`](MCUMain/firmware/README.md) |
| MuJoCo 模型 | [`MCUMain/model/README.md`](MCUMain/model/README.md) |
| 电机控制库 | [`MCUMain/motor/README.md`](MCUMain/motor/README.md) |
| 通信协议 | [`protocol/README.md`](protocol/README.md) |
| 桌面 USB 协议 | [`protocol/05-desk-usb.md`](protocol/05-desk-usb.md) |
| 视觉识别演示 | [`demo/hp60c_m6_viewer_apache2_20261230/`](demo/hp60c_m6_viewer_apache2_20261230/) |
| CAD 模型 | [`step/`](step/) |
| 电路工程文件 | [`hw/`](hw/) |
| 实机测试记录 | [`MCUMain/docs/desk-r25-tests.md`](MCUMain/docs/desk-r25-tests.md) |

仓库中的 `MCUMain/.venv/`、`MCUMain/build/`、`GUI/.dart_tool/` 和 `GUI/build/` 属于本地环境或构建产物，不作为源代码依赖。克隆仓库后按照下面的命令重新生成即可。

## 本地检查与上位机启动

以下协议检查无需连接机械臂。

```bash
python3 protocol/examples/frame-codec.py --self-test
python3 protocol/examples/check-desk.py
python3 protocol/examples/check.py
```

启动上位机需要 Flutter Linux 桌面工具链、CMake、C/C++ 编译环境、GTK 3、OpenGL 或 EGL 和 libserialport。

```bash
python3 -m venv MCUMain/.venv
MCUMain/.venv/bin/python -m pip install -r MCUMain/requirements.txt
(cd GUI && flutter pub get)
bash run_gui.sh
```

接入实机前，请核对关节限位、工位和末端参数。协议示例默认用于离线检查，不要将示例报文整段发送到实机。
