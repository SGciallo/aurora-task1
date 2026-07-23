/**
 * @file auto_aim_debug_mpc.cpp
 * @brief ★ 自瞄系统主程序（Debug + MPC版本） — 学这个文件就能理解整个系统 ★
 *
 * ┌─────────────────────────────────────────────────────────────────┐
 * │                        系统架构（双线程）                        │
 * │                                                                 │
 * │  主线程 (控制循环 ~100fps):                                       │
 * │    相机读图 → YOLO检测 → 跟踪器 → 解算+重投影可视化               │
 * │    │                                                            │
 * │    └─ target_queue ─→ 控制线程                                   │
 * │                                                                 │
 * │  控制线程 (10ms = 100Hz):                                        │
 * │    读目标 → Planner(MPC)规划出控制量 → 串口发给云台                │
 * │                                                                 │
 * └─────────────────────────────────────────────────────────────────┘
 *
 * 为什么分两个线程？
 *   - 视觉(YOLO+EKF)耗时长(~10-30ms)，如果串在一个线程里会降低控制频率
 *   - 云台需要高频控制(100Hz)才能稳定跟踪
 *   - 分离后: 视觉丢了不影响控制平滑输出
 *
 * 可视化窗口:
 *   左下角 "reprojection" 窗口:
 *     - 绿线框: YOLO实际检测的装甲板位置
 *     - 红线框: 重投影的理论位置（绿红重合→标定准确）
 *   按 Q 退出
 *
 * 命令行用法:
 *   ./auto_aim_debug_mpc configs/sentry.yaml
 */

#include <fmt/core.h>

#include <atomic>
#include <chrono>
#include <nlohmann/json.hpp>
#include <opencv2/opencv.hpp>
#include <thread>

// IO 层: 硬件
#include "io/camera.hpp"            // 大恒相机
#include "io/gimbal/gimbal.hpp"     // 串口云台通信

// 任务层: 视觉算法
#include "tasks/auto_aim/planner/planner.hpp"  // MPC 控制规划
#include "tasks/auto_aim/solver.hpp"            // PnP 位姿解算
#include "tasks/auto_aim/tracker.hpp"           // 目标跟踪(EKF)
#include "tasks/auto_aim/yolo.hpp"              // AI 检测

// 工具层
#include "tools/exiter.hpp"           // Ctrl+C 优雅退出
#include "tools/img_tools.hpp"        // 画线/画点
#include "tools/logger.hpp"           // 日志
#include "tools/math_tools.hpp"       // 角度转换
#include "tools/plotter.hpp"          // 实时数据可视化
#include "tools/thread_safe_queue.hpp" // 线程安全队列

using namespace std::chrono_literals;

// 命令行参数定义（OpenCV 风格）
const std::string keys =
  "{help h usage ? |                        | 输出命令行参数说明}"
  "{@config-path   | configs/sentry.yaml    | 位置参数，yaml配置文件路径 }";

int main(int argc, char * argv[])
{
  // ────────────────── 第1步: 初始化工具 ──────────────────
  tools::Exiter exiter;       // 捕获 Ctrl+C 信号，让程序优雅退出
  tools::Plotter plotter;     // 实时数据绘图（通过管道发给 PlotJuggler）

  // 解析命令行参数
  cv::CommandLineParser cli(argc, argv, keys);
  auto config_path = cli.get<std::string>(0);  // 配置文件路径
  if (cli.has("help") || config_path.empty()) {
    cli.printMessage();
    return 0;
  }

  // ────────────────── 第2步: 初始化硬件 ──────────────────
  // ★ 顺序重要！Gimbal 构造函数会阻塞等待第一帧串口数据
  io::Gimbal gimbal(config_path);     // 串口：和云台通信
  io::Camera camera(config_path);     // 相机：大恒 Galaxy

  // ────────────────── 第3步: 初始化算法模块 ──────────────────
  auto_aim::YOLO    yolo(config_path, true);   // YOLO 检测器（true=输出debug信息）
  auto_aim::Solver  solver(config_path);        // PnP 解算器
  auto_aim::Tracker tracker(config_path, solver); // 跟踪器（依赖Solver）
  auto_aim::Planner planner(config_path);        // MPC 控制规划器

  // ────────────────── 第4步: 创建线程间通信队列 ──────────────────
  // 容量1: 只保留最新的目标，老的目标自动丢弃（背压）
  tools::ThreadSafeQueue<std::optional<auto_aim::Target>, true> target_queue(1);
  // std::optional: 可以存"空值"表示当前没目标
  target_queue.push(std::nullopt);  // 初始化: 没目标

  // ════════════════════════════════════════════════════════════
  // 控制线程（独立运行，10ms周期）
  // ════════════════════════════════════════════════════════════
  std::atomic<bool> quit = false;
  auto plan_thread = std::thread([&]() {
    auto t0 = std::chrono::steady_clock::now();
    uint16_t last_bullet_count = 0;   // 用于检测是否开枪了

    while (!quit) {
      auto target = target_queue.front();  // 读最新的目标（阻塞等待）
      auto gs = gimbal.state();            // 读当前云台状态

      // ★ 核心: Planner 根据目标和弹速计算出最优控制量
      auto plan = planner.plan(target, gs.bullet_speed);

      // ★ 发送控制指令到云台
      gimbal.send(
        plan.control, plan.fire,
        plan.yaw, plan.yaw_vel, plan.yaw_acc,
        plan.pitch, plan.pitch_vel, plan.pitch_acc);

      // 检测是否开枪了（对比子弹计数）
      auto fired = gs.bullet_count > last_bullet_count;
      last_bullet_count = gs.bullet_count;

      // ───── 发送可视化数据到 PlotJuggler ─────
      nlohmann::json data;
      data["t"] = tools::delta_time(std::chrono::steady_clock::now(), t0);

      data["gimbal_yaw"]     = gs.yaw;
      data["gimbal_yaw_vel"] = gs.yaw_vel;
      data["gimbal_pitch"]   = gs.pitch;
      data["gimbal_pitch_vel"] = gs.pitch_vel;

      data["target_yaw"]   = plan.target_yaw;
      data["target_pitch"] = plan.target_pitch;

      data["plan_yaw"]     = plan.yaw;
      data["plan_yaw_vel"] = plan.yaw_vel;
      data["plan_yaw_acc"] = plan.yaw_acc;

      data["plan_pitch"]     = plan.pitch;
      data["plan_pitch_vel"] = plan.pitch_vel;
      data["plan_pitch_acc"] = plan.pitch_acc;

      data["fire"]  = plan.fire ? 1 : 0;    // 请求开火
      data["fired"] = fired ? 1 : 0;         // 实际开火

      if (target.has_value()) {
        data["target_z"]  = target->ekf_x()[4];  // Z坐标
        data["target_vz"] = target->ekf_x()[5];  // Z速度
        data["w"]         = target->ekf_x()[7];  // yaw角速度
      } else {
        data["w"] = 0.0;
      }

      plotter.plot(data);   // 发送到 PlotJuggler

      std::this_thread::sleep_for(10ms);   // 10ms = 100Hz 控制频率
    }
  });

  // ════════════════════════════════════════════════════════════
  // 主线程（视觉管道，按相机帧率运行）
  // ════════════════════════════════════════════════════════════
  cv::Mat img;
  std::chrono::steady_clock::time_point t;

  while (!exiter.exit()) {
    // ★ 步骤A: 读一帧图像 + 时间戳
    camera.read(img, t);

    // ★ 步骤B: 读取云台当前姿态（四元数）
    auto q = gimbal.q(t);
    solver.set_R_gimbal2world(q);   // 更新解算器里的云台→世界旋转

    // ★ 步骤C: YOLO 检测装甲板
    auto armors = yolo.detect(img);

    // ★ 步骤D: 跟踪器处理（过滤+状态机+EKF预测更新）
    auto targets = tracker.track(armors, t);

    // ★ 步骤E: 把目标发给控制线程
    if (!targets.empty())
      target_queue.push(targets.front());
    else
      target_queue.push(std::nullopt);   // 没目标 → 控制线程会停转

    // ───── 可视化: 画出重投影框 ─────
    if (!targets.empty()) {
      auto target = targets.front();

      // 绿线: 画历史装甲板位置（EKF跟踪轨迹）
      std::vector<Eigen::Vector4d> armor_xyza_list = target.armor_xyza_list();
      for (const Eigen::Vector4d & xyza : armor_xyza_list) {
        auto image_points =
          solver.reproject_armor(xyza.head(3), xyza[3], target.armor_type, target.name);
        tools::draw_points(img, image_points, {0, 255, 0});  // 绿色
      }

      // 红线: 画MPC规划器预测的瞄准点
      Eigen::Vector4d aim_xyza = planner.debug_xyza;
      auto image_points =
        solver.reproject_armor(aim_xyza.head(3), aim_xyza[3], target.armor_type, target.name);
      tools::draw_points(img, image_points, {0, 0, 255});    // 红色
    }

    // 缩小显示（原图太大，0.5倍显示）
    cv::resize(img, img, {}, 0.5, 0.5);
    cv::imshow("reprojection", img);

    auto key = cv::waitKey(1);
    if (key == 'q') break;   // 按 Q 退出
  }

  // ════════════════════════════════════════════════════════════
  // 清理: 停止所有线程
  // ════════════════════════════════════════════════════════════
  quit = true;
  if (plan_thread.joinable()) plan_thread.join();

  // 最后发一帧停止命令（mode=0，让云台停下来）
  gimbal.send(false, false, 0, 0, 0, 0, 0, 0);

  return 0;
}
