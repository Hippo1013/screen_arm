# 自动跟随用户视线的电脑支架

本项目用于验证“人脸姿态建模 + 屏幕支撑机械臂仿真”的联合链路：RealSense D435i 采集用户脸部姿态，MATLAB 仿真根据人脸方向向量计算屏幕目标位姿，并驱动机械臂让屏幕尽量正对用户。

做这个项目是为了解决一个日常问题：人坐着用电脑时一转头、一低头，屏幕就不正对视线了。本项目验证一条完整链路——相机测人脸方向，机械臂实时调整屏幕位姿，让屏幕始终正对用户、保持合适的观看距离；同时把“感知—决策—执行”的闭环做成可复现的仿真，方便后续研究跟随控制。

## 系统架构

```mermaid
flowchart LR
    A[RealSense D435i\nRGB-D + IMU] --> B[face_pose_module_v2\n3DDFA_V2 人脸方向\n+ IMU 俯仰角]
    B -->|UDP: t / valid / normal / imu.accel| C[MATLAB test_v4\n目标滤波 + 坐标变换]
    C --> D[视觉伺服\nDLS 差分 IK\n0.04 s 周期]
    D --> E[screen_arm URDF\nMATLAB / CoppeliaSim 仿真]
    E --> F[屏幕正对人脸\n距离 0.30–0.60 m]
```

数据流向：相机采集人脸姿态，v2 模块通过 UDP 只发送最新帧；MATLAB 端丢弃旧包，对人脸法向量做 slerp 死区滤波和角速度限速，变换到世界坐标系后计算屏幕目标位姿，再用阻尼最小二乘雅可比速度伺服每拍走一小步。`test_v3` 是离散触发式跟随的稳定对照组，`test_v4` 是实时视觉伺服的实验入口。

## 硬件要求

| 设备 | 说明 |
| --- | --- |
| Intel RealSense D435i | 深度相机，提供 RGB-D 图像和 IMU 数据 |
| Windows 电脑 | 当前开发与测试均在 Windows 上进行 |
| 桌面与屏幕 | 仿真中的桌面、机械臂和屏幕均为模型；现实测试时人脸应在相机前方约 75 cm、高约 20 cm，相机上仰约 15° |

本仓库目前只有仿真模型，没有实体机械臂硬件；所有跟随逻辑都在 MATLAB / CoppeliaSim 仿真中验证。

## 软件要求

| 软件 | 说明 |
| --- | --- |
| MATLAB（含 Robotics System Toolbox） | 运行仿真与 IK 伺服脚本，`checkcode` 静态检查 |
| CoppeliaSim | 机械臂场景仿真（`screen_arm/coppeliasim/`） |
| FreeCAD（可选） | 生成 / 修改机械臂与桌面模型（`screen_arm/generated/*.FCStd`） |
| Python 3.11 + conda | 人脸姿态模块；v1 环境 `screen_arm`，v2 环境 `screen_arm_v2`，各模块目录下有 `environment.yml` 和 `requirements.txt` |
| Intel RealSense SDK（pyrealsense2 2.58.1） | 相机驱动，由 conda 环境提供 |

v1 模块关键依赖：`mediapipe 0.10.35`、`opencv-python 4.13.0`、`numpy 2.4.6`；v2 模块关键依赖：`torch`、`torchvision`（3DDFA_V2）、`pyrealsense2`、`opencv-python`、`scipy 1.17.1`。

## 快速开始

1. 克隆仓库。
2. 创建并激活人脸模块环境（v2）：
   ```powershell
   conda env create -f face_pose_module_v2/environment.yml
   conda activate screen_arm_v2
   ```
3. 启动 v2 人脸姿态模块：
   ```powershell
   cd face_pose_module_v2
   conda activate screen_arm_v2
   python main.py --config config.yaml
   ```
4. 在 MATLAB 中运行实时伺服仿真：
   ```matlab
   addpath('test_v4', '-begin')
   demo_face_pose_screen_arm_realtime_servo_udp_avatar
   ```
5. 没有相机时，用无相机模式或合成发包器调试（见“推荐入口”和“常用验证命令”）。

## 当前模块
```text
face_pose_module/      第一版人脸平面建模模块，使用 RGB-D + MediaPipe
face_pose_module_v2/   第二版人脸姿态模块，使用 RGB + IMU + 3DDFA_V2
screen_arm/            桌面屏幕支撑机械臂模型、URDF、CoppeliaSim 场景和 MATLAB 分析脚本
test/                  第一版联合测试和固定人头目标位姿测试脚本
test_v2/               第二版人脸模块 UDP 联合测试脚本
test_v3/               离散触发式跟随稳定对照脚本，带 Steve 小人可视化
test_v4/               实时视觉伺服式连续跟随测试脚本
```

## 仓库结构

```text
face_pose_module/      第一版人脸平面建模模块（RGB-D + MediaPipe）
face_pose_module_v2/   第二版人脸姿态模块（RGB + IMU + 3DDFA_V2）
screen_arm/            机械臂 URDF、网格、CoppeliaSim 场景、FreeCAD 模型与 MATLAB 分析脚本
test/                  第一版联合测试与固定人头目标位姿测试
test_v2/               第二版人脸模块 UDP 联合测试
test_v3/               离散触发式跟随稳定对照脚本
test_v4/               实时视觉伺服连续跟随脚本与无相机发包器
report/                项目报告（LaTeX 论文）
关键参数.md             联合测试关键几何参数与 v4 伺服参数
后续开发方向.md         从离散跟随升级到实时视觉伺服的设计方向与 v4 落地状态
AGENT.md               开发记录、调试结论与后续 agent 须知
```

## 推荐入口
实时连续跟随联调优先使用 v2 人脸姿态模块和`test_v4`仿真脚本：
```matlab
addpath('test_v4', '-begin')
demo_face_pose_screen_arm_realtime_servo_udp_avatar
```
无相机调试模式：
```matlab
addpath('test_v4', '-begin')
demo_face_pose_screen_arm_realtime_servo_udp_avatar_no_camera
```
（不发 UDP，用键盘逐帧移动目标；需要 CoppeliaSim 配合联调）
无相机发包器：
```powershell
cd test_v4
conda activate screen_arm_v2
python tools\fake_pose_sender.py --frames 600 --fps 25 --mode figure8
```
（合成发包器会向 UDP 12345 发包）

## 关键测试脚本
人脸模块（v2）模型测试：
```powershell
cd face_pose_module_v2
conda activate screen_arm_v2
python main.py --config config.yaml
```
（默认输出人脸框、角度和姿态）
人脸模块（v2）UDP 联合测试：
```powershell
cd face_pose_module_v2
conda activate screen_arm_v2
python tests\udp_smoke_test.py
```
（发包端；收包端用 MATLAB 的`test_v2\run_udp_demo.m`，或`test_v2\test_udp_avatar.m`）
人脸模块（v1）模型测试：
```powershell
cd face_pose_module
conda activate screen_arm
python main.py --config config.yaml
```
（默认输出人脸框、角度和姿态）
人脸模块（v1）UDP 联合测试：
```powershell
cd face_pose_module
conda activate screen_arm
python tests\udp_smoke_test.py
```
（发包端；收包端用 MATLAB 的`test\run_udp_demo.m`，或`test\test_udp_avatar.m`）
固定目标位姿测试：
```matlab
test\run_discrete_follow_tests
```
（目标位置固定在桌面右上方，由 Steve 小人头和屏幕法线可视化）
实时伺服仿真（test_v4）：
```matlab
addpath('test_v4', '-begin')
demo_face_pose_screen_arm_realtime_servo_udp_avatar
```
（MATLAB 实时视觉伺服脚本）
无相机发包器（test_v4）：
```powershell
cd test_v4
conda activate screen_arm_v2
python tools\fake_pose_sender.py --frames 600 --fps 25 --mode figure8
```
（合成发包器会向 UDP 12345 发包）

## 路线图

已完成：

- 第一版人脸平面建模模块（RGB-D + MediaPipe）。
- 第二版人脸姿态模块（RGB + IMU + 3DDFA_V2），UDP 输出 `t` / `valid` / `normal` / `imu.accel`。
- `test_v3` 离散触发式跟随，作为稳定对照组。
- `test_v4` 实时视觉伺服式连续跟随第一版（2026-06-19 落地）：0.04 s 周期、DLS 差分 IK、目标滤波与看门狗粗到位恢复。

下一步：

- v4 参数调优：第一版参数偏保守，先验证连续输入下的稳定响应，再逐步放开。
- 相机外参标定：偏航角目前不能仅由 D435i IMU 绝对确定，如需更严谨的外参，增加手眼标定、棋盘格 / AprilTag 标定，或引入外部姿态传感器。
- 陀螺仪积分：`imu.gyro` 目前是角速度；如需严格用陀螺仪积分得到俯仰角，增加初始零点、时间积分和漂移校正。
- 实时性调优：1280x720 @ 30fps + IMU 实测约 16.5 FPS，如实时性不足，降到 848x480 或 640x480。

## 关键参数与后续方向
详细内容见[关键参数.md](关键参数.md)与[后续开发方向.md](后续开发方向.md)。下面只记录当前重要约定：
```text
屏幕大小：15.6 英寸、384.4 mm x 238.8 mm
屏幕安装位置：默认桌面后方，距桌面边缘（屏幕侧）95 mm
最佳观看距离：300–600 mm，期望 400 mm
人脸建议摆放：前方约 75 cm、高约 20 cm、相机上仰约 15°
人脸法向量：指向眼睛内侧（面部朝向相机）
伺服模式：test_v3 离散触发式跟随（稳定对照），test_v4 实时视觉伺服式连续跟随
```

## 安全注意事项

- 先在仿真里验证：没有相机时用无相机模式或 `test_v4/tools/fake_pose_sender.py` 合成发包器调试，不要直接上真人真相机联调。
- 目标不可达时系统会退化处理（尽量对准方向、尽量保持距离、UI 提示低可达性），不要强行绕过距离与限位约束。
- 伺服有限幅保护：旋转关节限速 70°/s、棱柱关节限速 0.15 m/s，目标法向量死区 1°、最大角速度 120°/s；改这些参数前先理解 [关键参数.md](关键参数.md) 里的 v4 参数表。
- 现实测试时保持桌面整洁、相机固定牢固；人脸与相机保持建议摆放（前方约 75 cm、高约 20 cm、相机上仰约 15°），避免相机晃动导致目标跳变。
- 本仓库是仿真项目，没有实体机械臂；如果未来接到实体机械臂，必须先重新评审限位、急停和人员安全距离，再通电联调。

## 常用验证命令
（请优先使用项目文档里已经确认过的命令；下面这条是 v2 模块最新的模型冒烟测试命令）
```powershell
cd face_pose_module_v2
conda activate screen_arm_v2
python tests\import_smoke_test.py --load-model
```

## 贡献指南

1. Fork 本仓库，在自己的分支上修改。
2. MATLAB 改动提交前跑 `checkcode`，保持静态检查干净（见“常用验证命令”）。
3. 涉及跟随逻辑的改动，先用无相机模式或合成发包器验证，再上真人联调。
4. 提交 PR 时说明改了什么、在哪个入口验证过；文档改动请写明依据来源（如关键参数、后续开发方向）。
5. 不要把个人绝对路径（如 `E:\robotics\...`）写进新代码；已有路径只出现在历史命令示例中。

## 许可证

本仓库目前没有 `LICENSE` 文件，按默认规则保留所有权利。如果需要复用或二次开发，请先与维护者确认许可证。
