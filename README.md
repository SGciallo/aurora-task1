# 任务一：整车自瞄系统

> Aurora 27 赛季视觉组暑训考核 — 任务一：整车考核
>
> 基于 [同济大学 SuperPower 战队 25 赛季自瞄开源代码](https://github.com/TongjiSuperPower/sp_vision_25)，
> 适配 Ubuntu 24.04

## 项目概述

完整自瞄视觉系统，运行在 NUC（小电脑）上，通过串口与下位机（STM32）通信，实现对移动装甲板的检测、位姿估计、轨迹预测与云台控制。本项目覆盖自瞄的完整链路：**相机采集 → YOLO 检测 → PnP 解算 → EKF 估计 → MPC 轨迹规划 → 串口控制**。

## 系统架构

```
┌──────────────────────────────────────────────────────────────┐
│                         NUC (上位机)                          │
│                                                              │
│  ┌─────────── 主线程 (视觉, ~30-100fps) ───────────────┐     │
│  │                                                        │     │
│  │  相机 (大恒MER-139 / 海康MV-CS016)                      │     │
│  │    │                                                   │     │
│  │    ▼                                                   │     │
│  │  YOLOv5/v8/v11 (OpenVINO GPU推理)                      │     │
│  │    │ 输出: 4个角点像素坐标 + 分类结果                     │     │
│  │    ▼                                                   │     │
│  │  PnP 解算 (solvePnP IPPE)                              │     │
│  │    │ 输出: 装甲板3D位置 + yaw/pitch角度                  │     │
│  │    ▼                                                   │     │
│  │  EKF 跟踪器 (扩展卡尔曼滤波)                             │     │
│  │    │ 输出: 平滑的位置/速度/角速度估计                     │     │
│  │    ▼                                                   │     │
│  │  重投影验证 (可视化: 绿框=检测, 红框=重投影)            │     │
│  │                                                        │     │
│  │    └─ target_queue ─▶                                  │     │
│  └────────────────────────────────────────────────────────┘     │
│                          │                                      │
│  ┌────────── 控制线程 (100Hz) ──────────────────────────┐     │
│  │                                                        │     │
│  │  MPC 轨迹规划器 (TinyMPC)                                │     │
│  │    │ 输入: EKF估计的目标状态                             │     │
│  │    │ 输出: 优化后的云台目标角度 + 前馈速度/加速度         │     │
│  │    ▼                                                   │     │
│  │  开火决策 + 弹道解算                                    │     │
│  │    ▼                                                   │     │
│  │  串口发送 (VisionToGimbal, 29字节)                       │     │
│  └────────────────────────────────────────────────────────┘     │
│                          │                                      │
└──────────────────────────┼──────────────────────────────────────┘
                           │ USB串口
                           ▼
┌──────────────────────────────────────────────────────────────┐
│                    STM32F407 (下位机)                          │
│                                                              │
│  串口接收 → 模式切换 → 串级PID (角度环+速度环)                   │
│    → CAN → GM6020电机 (yaw + pitch)                           │
│                                                              │
│  反馈: BMI088 IMU → 四元数 + 角速度 → 串口回传                  │
└──────────────────────────────────────────────────────────────┘
```

**双线程设计原因**：
- 视觉处理（YOLO + EKF）耗时长（~10-30ms），如果串在单线程会降低控制频率
- 云台需要高频控制（100Hz）才能稳定跟踪
- 分离后视觉帧丢失不影响控制平滑输出

## 文件结构

```
(sp_vision_25 改编版)/
│
├── src/                          ── 应用层：各兵种主程序 ──
│   ├── auto_aim_debug_mpc.cpp     ★ 自瞄主程序（Debug + MPC版）
│   ├── mt_auto_aim_debug.cpp      自瞄主程序（多线程版）
│   ├── standard.cpp / standard_mpc.cpp   标准步兵程序
│   ├── sentry.cpp / sentry_debug.cpp    哨兵程序
│   ├── sentry_bp.cpp / sentry_multithread.cpp  哨兵多线程
│   ├── auto_buff_debug.cpp       打符程序
│   ├── uav.cpp / uav_debug.cpp   无人机程序
│   ├── capture_dataset.cpp       数据集采集程序
│   └── small_gimbal.cpp          小云台程序
│
├── tasks/                        ── 功能层：核心算法 ──
│   ├── auto_aim/                 ★ 自瞄算法模块
│   │   ├── armor.cpp/hpp          装甲板数据结构
│   │   ├── solver.cpp/hpp          ★ PnP 位姿解算 + yaw优化 + 重投影
│   │   ├── tracker.cpp/hpp         ★ EKF 跟踪器（目标状态估计）
│   │   ├── aimer.cpp/hpp           瞄准决策（开火判断）
│   │   ├── shooter.cpp/hpp         发射机构控制
│   │   ├── voter.cpp/hpp           多检测器投票融合
│   │   ├── detector.cpp/hpp        传统CV检测器（备用）
│   │   ├── yolo.cpp/hpp            YOLO检测器接口
│   │   ├── yolos/
│   │   │   ├── yolov5.cpp/hpp      YOLOv5 (OpenVINO)
│   │   │   ├── yolov8.cpp/hpp      YOLOv8 (OpenVINO)
│   │   │   └── yolo11.cpp/hpp      YOLOv11 (OpenVINO)
│   │   ├── classifier.cpp/hpp      装甲板分类器（数字识别）
│   │   ├── planner/                ★ MPC 轨迹规划器
│   │   │   ├── planner.cpp/hpp      规划器主体
│   │   │   └── tinympc/            TinyMPC 求解器
│   │   └── multithread/            多线程检测方案
│   ├── auto_buff/                 打符（能量机关）算法
│   └── omniperception/            全向感知算法
│
├── io/                           ── 硬件抽象层 ──
│   ├── camera.cpp/hpp             相机抽象接口
│   ├── gimbal/gimbal.cpp/hpp      ★ 串口通信（Gimbal协议）
│   ├── cboard.cpp/hpp             CAN通信（CBoard协议）
│   ├── galaxy/                    大恒相机 SDK
│   ├── hikrobot/                  海康相机 SDK
│   ├── mindvision/                迈德威视相机 SDK
│   ├── usbcamera/                 USB通用相机
│   ├── dm_imu/                    达妙IMU驱动
│   ├── ros2/                      ROS2通信接口
│   └── serial/                    串口库
│
├── calibration/                  ── 标定程序 ──
│   ├── calibrate_camera.cpp       相机内参标定
│   ├── calibrate_handeye.cpp      手眼标定
│   ├── calibrate_robotworld_handeye.cpp  手眼标定+标定板位姿
│   ├── capture.cpp                标定数据采集
│   └── capture_calib.cpp          标定板图像采集
│
├── tests/                        ── 独立测试程序 ──
│   ├── gimbal_test.cpp            串口通信测试 ★
│   ├── auto_aim_test.cpp          自瞄视频回放测试
│   ├── camera_detect_test.cpp     相机+检测测试
│   ├── handeye_test.cpp           手眼标定测试
│   ├── planner_test.cpp           规划器实车测试
│   ├── planner_test_offline.cpp   规划器离线测试
│   ├── detector_video_test.cpp    检测器视频测试
│   ├── camera_test.cpp            相机测试
│   ├── minimum_vision_system.cpp  最小视觉系统
│   └── ...共22个测试程序
│
├── tools/                        ── 工具层 ──
│   ├── extended_kalman_filter.cpp/hpp  ★ 扩展卡尔曼滤波器
│   ├── math_tools.cpp/hpp          数学工具
│   ├── trajectory.cpp/hpp          弹道解算
│   ├── pid.cpp/hpp                 PID控制器
│   ├── plotter.cpp/hpp             ★ PlotJuggler数据实时绘图
│   ├── recorder.cpp/hpp            视频录制（类似rosbag）
│   ├── logger.cpp/hpp              日志系统
│   ├── thread_safe_queue.hpp       线程安全队列
│   ├── thread_pool.hpp             线程池
│   ├── crc.cpp/hpp                 CRC校验
│   ├── yaml.hpp                    YAML配置解析
│   ├── ransac_sine_fitter.cpp/hpp  RANSAC正弦拟合
│   ├── exiter.cpp/hpp              Ctrl+C优雅退出
│   └── img_tools.cpp/hpp           图像工具
│
├── configs/                      ── 配置文件 ──
│   ├── standard3.yaml             ★ 标准步兵3号配置（标定参数）
│   ├── standard4.yaml             标准步兵4号配置
│   ├── sentry.yaml                哨兵配置
│   ├── uav.yaml                   无人机配置
│   ├── calibration.yaml           标定参数
│   ├── camera.yaml                相机参数
│   └── demo.yaml                  演示配置
│
└── assets/                       ── 模型与素材 ──
    ├── yolov5.bin / .xml          YOLOv5 模型
    ├── yolov8.bin / .xml          YOLOv8 模型
    ├── yolo11.bin / .xml          YOLOv11 模型
    ├── tiny_resnet.onnx           数字分类模型
    ├── best2-sim.onnx             YOLO仿真模型
    ├── calib_imgs/                标定图片
    └── demo/                      演示视频
```

## 核心模块详解

### 1. 数据流

```
相机图像 + 时间戳
    │
    │  从下位机获取对应时刻的四元数（IMU姿态）
    ▼
YOLO 检测 → [4个像素坐标] + [分类结果]
    │
    ▼
PnP 解算  → [3D位置] + [yaw/pitch角度]
    │
    ▼
EKF 估计器 → [平滑的位置、速度、角速度估计]
    │
    ▼
MPC 规划器 → [优化后的瞄准位置] + [前馈速度/加速度]
    │
    ▼
串口发送   → VisionToGimbal（mode + yaw/pitch + 前馈）
```

### 2. EKF 跟踪器 (`tasks/auto_aim/tracker.cpp`)

- 状态量：目标旋转中心位置、速度、yaw旋转角度、角速度
- 利用 EKF 融合多帧检测结果，实现平滑的位姿估计
- 支持短暂丢失后的外推预测

### 3. MPC 轨迹规划器 (`tasks/auto_aim/planner/`)

同济自瞄核心创新：用轨迹规划替代传统分段决策。
- **提前减速策略**：预测装甲板即将切换时，提前减速向下一个装甲板过渡
- **轨迹重合度**：云台轨迹与射击轨迹越重合，击杀时间越短
- **开火决策**：基于预测轨迹和实际轨迹的偏差，精确判断开火时机
- 使用 TinyMPC 二次规划求解器（求解耗时 < 1ms）

### 4. 重投影验证

检测结果与PnP解算结果的双重验证：
- 绿线框：YOLO 实际检测的装甲板位置
- 红线框：PnP 解算后重投影的理论位置
- 绿红重合 → 标定准确（重投影误差 < 0.2px）

### 5. 标定系统 (`calibration/`)

| 程序 | 功能 |
|---|---|
| `capture.cpp` | 采集标定板图像 |
| `calibrate_camera.cpp` | 计算内参矩阵 + 畸变系数（棋盘格/Charuco） |
| `calibrate_handeye.cpp` | 计算 R_camera2gimbal + t_camera2gimbal（手眼标定） |

**当前标定参数**（`configs/standard3.yaml`）：
- 相机内参：`f_x=1785.49, f_y=1785.03, c_x=672.48, c_y=559.90`
- 重投影误差：**0.1820 px**
- 已写入完整的手眼标定矩阵

## 串口通信协议

### Vision → Gimbal（上位机发送，29字节）

| 偏移 | 大小 | 字段 | 说明 |
|---|---|---|---|
| 0 | 2B | head | 帧头 0x5A 0xA5 |
| 2 | 1B | mode | 控制模式（0=IDLE, 1=AUTO_AIM, 2=SMALL_BUFF, 3=BIG_BUFF） |
| 3 | 4B | yaw | yaw目标角度（rad） |
| 7 | 4B | yaw_vel | yaw角速度前馈（rad/s） |
| 11 | 4B | yaw_acc | yaw角加速度前馈（rad/s²） |
| 15 | 4B | pitch | pitch目标角度（rad） |
| 19 | 4B | pitch_vel | pitch角速度前馈（rad/s） |
| 23 | 4B | pitch_acc | pitch角加速度前馈（rad/s²） |
| 27 | 2B | tail | 帧尾 0x7F 0xFE |

### Gimbal → Vision（下位机回传，43字节）

| 偏移 | 大小 | 字段 | 说明 |
|---|---|---|---|
| 0 | 2B | head | 帧头 0x5A 0xA5 |
| 2 | 1B | mode | 当前模式 |
| 3 | 16B | q[4] | IMU四元数（w,x,y,z） |
| 19 | 4B | yaw | 当前yaw角度（rad） |
| 23 | 4B | yaw_vel | 当前yaw角速度（rad/s） |
| 27 | 4B | pitch | 当前pitch角度（rad） |
| 31 | 4B | pitch_vel | 当前pitch角速度（rad/s） |
| 35 | 4B | bullet_speed | 弹速（m/s） |
| 39 | 2B | bullet_count | 剩余弹量 |
| 41 | 2B | tail | 帧尾 0x7F 0xFE |

## 编译与运行

### 环境要求
- Ubuntu 24.04（原版为 22.04，已适配）
- C++17, CMake ≥ 3.16
- OpenCV ≥ 4.x, Eigen3, spdlog, fmt, yaml-cpp
- OpenVINO 2024+（YOLO 推理加速）
- Ceres Solver（非线性优化，MPC依赖）
- ROS2（哨兵/UAV 通信，步兵可无）

### 安装依赖
```bash
sudo apt install -y cmake g++ \
    libopencv-dev libeigen3-dev libfmt-dev \
    libspdlog-dev libyaml-cpp-dev \
    libusb-1.0-0-dev nlohmann-json3-dev \
    libceres-dev
```

### 编译
```bash
cmake -B build -DCMAKE_BUILD_TYPE=Release
make -C build -j$(nproc)
```

### 运行

```bash
# 主程序（标准步兵，使用 standard3.yaml 配置）
./build/auto_aim_debug_mpc configs/standard3.yaml

# 串口通信测试（考核必测项）
./build/gimbal_test configs/standard3.yaml

# 相机测试
./build/camera_detect_test configs/standard3.yaml

# 规划器离线测试（用录制视频）
./build/planner_test_offline configs/standard3.yaml /path/to/video.avi
```

## 配置文件说明 (`configs/standard3.yaml`)

| 分类 | 参数 | 说明 |
|---|---|---|
| 敌方颜色 | `enemy_color` | `"red"` 或 `"blue"` |
| YOLO | `yolo_name` / `device` / `min_confidence` | 模型选择、推理设备、置信度阈值 |
| ROI | `use_roi` / `roi` | 感兴趣区域 |
| 跟踪器 | `min_detect_count` / `max_temp_lost_count` | 跟踪确认/丢失容忍帧数 |
| 瞄准 | `yaw_offset` / `pitch_offset` | 瞄准偏置 |
| 射击 | `auto_fire` / `first_tolerance` / `second_tolerance` | 自动开火开关及容差 |
| 标定 | `camera_matrix` / `distort_coeffs` | 相机内参 + 畸变 |
| 标定 | `R_camera2gimbal` / `t_camera2gimbal` | 手眼变换矩阵 |
| 串口 | `com_port` / `can_interface` | 串口/CAN设备路径 |
| 规划器 | `fire_thresh` / `max_yaw_acc` / `Q/R` | MPC参数 |

## 各测试程序用途

| 程序 | 考核关联 | 功能 |
|---|---|---|
| `gimbal_test` | 串口通信（5分） | 验证上下位机双向通信 |
| `handeye_test` | 标定验证 | 验证手眼标定矩阵的正确性 |
| `auto_aim_test` | 位姿估计（10分） | 用录制视频回放，验证PnP解算 |
| `camera_detect_test` | 调试辅助 | 相机 + 检测器联合测试 |
| `planner_test_offline` | 调试辅助 | 离线测试MPC规划器 |

## 开发过程中的关键问题与解决

1. **Ubuntu 24.04 适配**：原版源码面向 22.04 → 更新依赖版本、适配新版 OpenCV API 变更
2. **串口权限**：普通用户无串口读写权限 → 配置 udev 规则，将串口设备绑定到 `/dev/gimbal`
3. **标定精度**：手眼标定收敛困难 → 使用多种标定板位姿采集数据，使用 robot-world-handeye 算法
4. **MPC 控制效果**：云台响应急加速时有滞后 → 通过 Planner 发送速度/加速度前馈，下位机串级PID配合
5. **多兵种适配**：不同兵种相机位置、IMU安装不同 → 通过配置文件分离各兵种参数

## 参考资料

- 原作：同济大学 SuperPower 战队 [sp_vision_25](https://github.com/TongjiSuperPower/sp_vision_25)
- TinyMPC：[TinyMPC](https://github.com/TinyMPC/TinyMPC)
- 考核文档：《Aurora 27 赛季视觉组暑训考核方案》

## 考核相关

- **考核任务**：任务一 — 整车考核（基础考核 45分 + 射击 55分）
- **可完成项**：串口通信（5分）、内外参标定（10分）、位姿估计与重投影验证（10分）、跟踪靶车（10分）、技术文档与现场问答（10分）
- **暂不考核**：击打静止靶（25分）、击打旋转靶（30分）— 机器人暂无法射击
- **截止时间**：2026年7月25日
