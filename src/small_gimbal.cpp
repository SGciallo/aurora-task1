/**
 * @file small_gimbal.cpp
 * @brief 小云台自瞄程序（简化版）
 *
 * 考核任务二方向A：从零重构桌面小云台视觉跟踪系统
 *
 * 数据流: 相机 → YOLO检测 → PnP解算 → 简化跟踪 → atan2算角度 → 串口发云台
 *
 * 和哨兵主程序(auto_aim_debug_mpc.cpp)的主要区别:
 *   1. 去掉 MPC Planner，直接用 atan2 算角度
 *   2. 简化 Tracker（EMA 平滑代替 EKF，三状态代替五状态）
 *   3. 去掉子弹弹道、发射器、PlotJuggler 等比赛才需要的功能
 *   4. 单线程，不分开控制线程和视觉线程
 */

#include <chrono>
#include <opencv2/opencv.hpp>
#include <yaml-cpp/yaml.h>

#include "io/camera.hpp"
#include "io/gimbal/gimbal.hpp"
#include "tasks/auto_aim/armor.hpp"
#include "tasks/auto_aim/solver.hpp"
#include "tasks/auto_aim/yolo.hpp"
#include "tools/exiter.hpp"
#include "tools/logger.hpp"
#include "tools/math_tools.hpp"

using namespace std::chrono_literals;
using namespace auto_aim;

// ─────────────────────────────────────────────────────────────────────────────
// 简化版跟踪器: 状态机 + EMA(指数移动平均)平滑
// ─────────────────────────────────────────────────────────────────────────────
class SimpleTracker {
  enum State { LOST, DETECTING, TRACKING };

  State state_ = LOST;
  int detect_count_ = 0;   // 连续检测到目标的帧数
  int lost_count_ = 0;     // 连续丢失目标的帧数

  // 平滑后的目标角度 (用 EMA 滤波)
  double smooth_yaw_ = 0.0;
  double smooth_pitch_ = 0.0;
  double prev_smooth_yaw_ = 0.0;    // 上一帧的角度，用于估算角速度
  double prev_smooth_pitch_ = 0.0;
  double yaw_vel_ = 0.0;            // 目标角速度 (rad/s)
  double pitch_vel_ = 0.0;

  // 上一帧追踪的目标 3D 位置 (用于丢失时预测、匹配最近的装甲板)
  Eigen::Vector3d last_pos_{0, 0, 0};
  ArmorName last_name_ = ArmorName::not_armor;

  static constexpr int MIN_DETECT_COUNT = 5;   // 连续5帧才确认跟踪
  static constexpr int MAX_LOST_COUNT = 25;    // 连续25帧丢失才放弃
  static constexpr double EMA_ALPHA = 0.5;     // EMA平滑系数 (0.5 = 更稳，减少YOLO噪点影响)

 public:
  /**
   * @brief 每帧调用: 用 YOLO 检测结果更新跟踪状态
   * @param armors  这一帧检测到的所有装甲板 (要求已做完 PnP 解算)
   * @return true 有有效目标, false 无目标
   */
  bool update(std::list<Armor> & armors)
  {
    // ── 找和上一帧跟踪目标最匹配的装甲板 ──
    Armor * best = nullptr;
    double best_dist = 1e9;

    for (auto & a : armors) {
      if (state_ != LOST && a.name != last_name_) continue;  // 跟踪中只看同名
      double d = (a.xyz_in_gimbal - last_pos_).norm();       // 3D距离
      if (d < best_dist) {
        best_dist = d;
        best = &a;
      }
    }

    bool found = (best != nullptr);

    // ── 状态机 ──
    switch (state_) {
      case LOST:
        if (!found) return false;
        // LOST 状态下 last_pos_ 是 {0,0,0}，距离参考无意义，直接接受首个检测
        state_ = DETECTING;
        detect_count_ = 1;
        last_pos_ = best->xyz_in_gimbal;
        prev_pos_ = last_pos_;
        last_vel_ = {0, 0, 0};
        last_name_ = best->name;
        break;

      case DETECTING:
        if (found && best_dist < 0.5) {
          detect_count_++;
          lost_count_ = 0;                      // 重置丢失计数
          prev_pos_ = last_pos_;              // 保存旧位置
          last_pos_ = best->xyz_in_gimbal;
          last_vel_ = (last_pos_ - prev_pos_) * 33.0;  // 估算速度 (m/s)
          if (detect_count_ >= MIN_DETECT_COUNT) state_ = TRACKING;
        } else {
          // 容忍短暂丢帧，需连续3帧丢失才放弃（防止单帧丢失导致抽搐）
          if (++lost_count_ >= 3) {
            detect_count_ = 0;
            lost_count_ = 0;
            state_ = LOST;
          }
        }
        break;

      case TRACKING:
        if (found) {
          prev_pos_ = last_pos_;              // 保存旧位置
          last_pos_ = best->xyz_in_gimbal;
          last_vel_ = (last_pos_ - prev_pos_) * 33.0;  // 实时更新速度
          lost_count_ = 0;
        } else {
          lost_count_++;
          update_prediction();  // 丢失期间用速度外推位置 → 下游自动算出预测角度
          if (lost_count_ > MAX_LOST_COUNT) {
            state_ = LOST;
            last_vel_ = {0, 0, 0};
            return false;
          }
        }
        break;
    }

    // ── 计算目标角度 (仅当有检测时从last_pos_反算; EXTRAP时角度已由update_prediction更新) ──
    if (state_ != TRACKING || lost_count_ == 0) {
      double x = last_pos_.x();
      double y = last_pos_.y();
      double z = last_pos_.z();

      double raw_yaw = -std::atan2(y, x);  // 负号: 相机X轴朝右, 云台Y轴朝左
      double raw_pitch = -std::atan2(z, std::sqrt(x * x + y * y));  // 负号: 相机Y轴朝下, 云台Z轴朝上

      // ── EMA 平滑 (防止 YOLO 噪点导致云台抖动) ──
      prev_smooth_yaw_ = smooth_yaw_;
      prev_smooth_pitch_ = smooth_pitch_;
      if (state_ == DETECTING && detect_count_ == 1) {
        // 第一帧直接用观测值
        smooth_yaw_ = raw_yaw;
        smooth_pitch_ = raw_pitch;
        yaw_vel_ = 0.0;
        pitch_vel_ = 0.0;
      } else {
        smooth_yaw_ = EMA_ALPHA * raw_yaw + (1 - EMA_ALPHA) * smooth_yaw_;
        smooth_pitch_ = EMA_ALPHA * raw_pitch + (1 - EMA_ALPHA) * smooth_pitch_;
        // 角速度估算: 角度变化 / 帧间隔 (约0.03s, ~33fps)
        yaw_vel_ = (smooth_yaw_ - prev_smooth_yaw_) * 33.0;
        pitch_vel_ = (smooth_pitch_ - prev_smooth_pitch_) * 33.0;
      }
    }

    return true;
  }

  /// 获取平滑后的目标 yaw 角度 (rad)
  double yaw() const { return smooth_yaw_; }
  /// 获取平滑后的目标 pitch 角度 (rad)
  double pitch() const { return smooth_pitch_; }
  /// 目标 yaw 角速度 (rad/s), 用于丢失时外推
  double yaw_vel() const { return yaw_vel_; }
  /// 目标 pitch 角速度 (rad/s)
  double pitch_vel() const { return pitch_vel_; }
  /// 是否正在跟踪目标
  bool is_tracking() const { return state_ == TRACKING || state_ == DETECTING; }
  /// 当前状态名 (用于调试输出)
  const char * state_str() const
  {
    switch (state_) {
      case LOST: return "LOST";
      case DETECTING: return "DETECTING";
      case TRACKING: return lost_count_ > 0 ? "EXTRAP" : "TRACKING";
    }
    return "?";
  }

 private:
  Eigen::Vector3d prev_pos_{0, 0, 0};  // 再上一帧位置，用于差分计算速度
  Eigen::Vector3d last_vel_{0, 0, 0};  // 目标速度 (m/s)，用于丢失时外推

  /// 丢失目标时用角度速度外推，避免3D坐标变换引入的符号和放大问题
  void update_prediction()
  {
    double dt = 0.03;
    smooth_yaw_ += yaw_vel_ * dt;
    smooth_pitch_ += pitch_vel_ * dt;
    // 10帧(~0.3s)后逐渐衰减速度
    if (lost_count_ > 10) {
      double decay = 1.0 - 0.04 * (lost_count_ - 10);
      yaw_vel_ *= std::max(0.2, decay);
      pitch_vel_ *= std::max(0.2, decay);
    }
  }
};


// ─────────────────────────────────────────────────────────────────────────────
// 主程序
// ─────────────────────────────────────────────────────────────────────────────
int main(int argc, char * argv[])
{
  // ── 解析命令行参数 ──
  cv::CommandLineParser cli(argc, argv,
    "{help h  |        | 显示帮助}"
    "{@config | configs/sentry.yaml | 配置文件路径}"
  );
  if (cli.has("help")) {
    cli.printMessage();
    return 0;
  }
  auto config_path = cli.get<std::string>(0);

  // ── 读配置: 敌方颜色 ──
  auto yaml = YAML::LoadFile(config_path);
  auto enemy_color = (yaml["enemy_color"].as<std::string>() == "red")
                       ? Color::red
                       : Color::blue;
  double min_conf = yaml["min_confidence"].as<double>();

  // ── 初始化硬件 ──
  tools::Exiter exiter;                      // 捕获 Ctrl+C
  tools::logger()->info("正在打开串口...");
  io::Gimbal gimbal(config_path);            // 串口 (会阻塞直到收到第一帧)
  tools::logger()->info("正在打开相机...");
  io::Camera camera(config_path);            // 相机

  // ── 初始化算法模块 ──
  tools::logger()->info("正在加载 YOLO 模型...");
  auto_aim::YOLO yolo(config_path, false);   // false = 不输出 debug 信息
  auto_aim::Solver solver(config_path);       // PnP 解算器

  // ── 简化跟踪器 ──
  SimpleTracker tracker;

  // ── 主循环变量 ──
  cv::Mat img;
  std::chrono::steady_clock::time_point t;
  int frame_count = 0;
  tools::logger()->info("小云台自瞄启动完成，开始跟踪...");

  // ═══════════════════════════════════════════════════════════════════════════
  // 主循环
  // ═══════════════════════════════════════════════════════════════════════════
  while (!exiter.exit()) {
    // ── 步骤1: 读一帧图像 ──
    camera.read(img, t);

    // ── 步骤2: YOLO 检测装甲板 ──
    auto all_armors = yolo.detect(img, frame_count);

    // ── 调试: 红色框 = 所有检测结果（未过滤） ──
    for (const auto & a : all_armors) {
      if (a.points.size() < 4) continue;
      std::vector<cv::Point> pts;
      for (const auto & p : a.points) pts.emplace_back(p.x, p.y);
      cv::polylines(img, pts, true, {0, 0, 255}, 1);
      cv::putText(img,
        fmt::format("{} {} {:.2f}", COLORS[a.color], ARMOR_NAMES[a.name], a.confidence),
        pts[0], cv::FONT_HERSHEY_SIMPLEX, 0.4, {0, 0, 255}, 1);
    }

    // ── 步骤2.5: 过滤 (颜色 + 置信度) ──
    auto armors = all_armors;
    armors.remove_if([&](const Armor & a) {
      return a.color != enemy_color || a.confidence < min_conf;
    });

    // ── 步骤3: PnP 解算每个装甲板的3D位置 ──
    for (auto & a : armors) {
      solver.solve(a);
    }

    // ── 步骤4: 简化跟踪 ──
    bool has_target = tracker.update(armors);

    // ── 步骤5: 发送控制指令 ──
    auto gs = gimbal.state();
    // target_yaw/pitch 本身是 PnP 算出的相对角度（相机到目标的偏角）
    // 云台只响应约 50-70% 的指令，用 GAIN 补偿
    constexpr float YAW_GAIN = 1.0f;
    constexpr float PITCH_GAIN = 1.0f;
    if (has_target) {
      float target_yaw = tracker.yaw();
      float target_pitch = tracker.pitch();
      float cmd_yaw = gs.yaw + YAW_GAIN * target_yaw;
      float cmd_pitch = gs.pitch - PITCH_GAIN * target_pitch;  // pitch方向与yaw相反，取负
      gimbal.send(true, false, cmd_yaw, 3.0f, 0, cmd_pitch, 3.0f, 0);  // rad/s (固件用弧度)
      if (frame_count < 10 || frame_count % 10 == 0)
        tools::logger()->info(
          "[TRACK #{:3d}] {} | target_yaw={:+.1f}deg target_pit={:+.1f}deg | "
          "GIMBAL yaw={:.1f}deg pit={:.1f}deg",
          frame_count, tracker.state_str(),
          target_yaw*57.3, target_pitch*57.3,
          gs.yaw*57.3, gs.pitch*57.3);
    } else {
      // 没有目标时保持当前位置，防止云台漂移
      gimbal.send(true, false, gs.yaw, 1.0f, 0, gs.pitch, 1.0f, 0);  // rad/s
      if (frame_count < 10 || frame_count % 30 == 0)
        tools::logger()->info("[LOST #{:3d}] 等待目标...", frame_count);
    }

    // ── 步骤6: 可视化 ──
    for (const auto & a : armors) {
      if (a.points.size() < 4) continue;  // 跳过不完整的检测
      // 画装甲板包围框 (转成整数点，cv::polylines 才能画)
      std::vector<cv::Point> pts;
      for (const auto & p : a.points) pts.emplace_back(p.x, p.y);
      cv::polylines(img, pts, true, {0, 255, 0}, 2);
      // 标注: 编号 + 距离
      auto dist = a.xyz_in_gimbal.norm();  // 距离 (m)
      cv::putText(img,
        fmt::format("{} {:.1f}m", ARMOR_NAMES[a.name], dist),
        pts[0], cv::FONT_HERSHEY_SIMPLEX, 0.5, {0, 255, 0}, 1);
    }

    // 状态信息
    cv::putText(img,
      fmt::format("State: {} | yaw={:.2f} pitch={:.2f}",
        tracker.state_str(), tracker.yaw() * 57.3, tracker.pitch() * 57.3),
      {10, 30}, cv::FONT_HERSHEY_SIMPLEX, 0.6, {0, 255, 255}, 2);

    cv::imshow("Small Gimbal", img);
    auto key = cv::waitKey(1);
    if (key == 'q' || key == 27) break;  // Q 或 ESC 退出

    frame_count++;
  }

  // ── 清理 ──
  gimbal.send(false, false, 0, 0, 0, 0, 0, 0);  // 停转
  tools::logger()->info("小云台自瞄已退出");
  return 0;
}
