/**
 * @file aimer.cpp
 * @brief 瞄准器 —— 计算"该瞄哪"和"该瞄多远之后的位置"
 *
 * ┌─────────────────────────────────────────────────────────────┐
 * │                    瞄准器做什么                             │
 * │                                                           │
 * │  1. 时间补偿: 子弹飞过去要时间，瞄准的是"子弹到达时目标的位置" │
 * │                 不是"目标当前的位置"                          │
 * │  2. 选装甲板: 发现多个装甲板时（跳变/小陀螺），选最容易打的    │
 * │  3. 弹道计算: 子弹受重力+空气阻力，不是直线，要解弹道方程     │
 * │  4. 迭代收敛: 弹道飞行时间和目标运动相互依赖 → 迭代求解       │
 * │                                                           │
 * │  输出: [是否有效, 是否开火, yaw角度, pitch角度]               │
 * └─────────────────────────────────────────────────────────────┘
 *
 * 关键概念:
 *   - 提前量: 子弹飞0.1秒，目标在0.1秒内能移动多少？要瞄准那个提前位置
 *   - 弹道: 子弹不是直线，有重力下坠，需要仰角补偿
 *   - 小陀螺: 目标快速旋转时，选正在"朝向自己"的装甲板打
 *   - 锁定模式: 当两个装甲板都45°面向你时，锁定一个不打另一个（防止来回切换）
 */

#include "aimer.hpp"

#include <yaml-cpp/yaml.h>

#include <cmath>
#include <vector>

#include "tools/logger.hpp"
#include "tools/math_tools.hpp"
#include "tools/trajectory.hpp"

namespace auto_aim
{
Aimer::Aimer(const std::string & config_path)
: left_yaw_offset_(std::nullopt), right_yaw_offset_(std::nullopt)
{
  auto yaml = YAML::LoadFile(config_path);

  // 角度偏移（度 → 弧度, ÷57.3）
  // 为什么需要偏移？相机可能装歪了，或者子弹出口和云台中心不重合
  yaw_offset_   = yaml["yaw_offset"].as<double>() / 57.3;
  pitch_offset_ = yaml["pitch_offset"].as<double>() / 57.3;

  // 小陀螺判别阈值: 装甲板朝向在 coming_angle 内 = "正在出现"，在 leaving_angle 内 = "正在消失"
  comming_angle_ = yaml["comming_angle"].as<double>() / 57.3;
  leaving_angle_ = yaml["leaving_angle"].as<double>() / 57.3;

  // 延迟时间: 高/低速目标用不同的延迟（高速目标需要更大提前量）
  high_speed_delay_time_ = yaml["high_speed_delay_time"].as<double>();
  low_speed_delay_time_  = yaml["low_speed_delay_time"].as<double>();
  decision_speed_        = yaml["decision_speed"].as<double>();  // 多少rad/s算"高速"

  // 左右开火模式（只有部分车有），可选的偏移
  if (yaml["left_yaw_offset"].IsDefined() && yaml["right_yaw_offset"].IsDefined()) {
    left_yaw_offset_  = yaml["left_yaw_offset"].as<double>() / 57.3;
    right_yaw_offset_ = yaml["right_yaw_offset"].as<double>() / 57.3;
    tools::logger()->info("[Aimer] successfully loading shootmode");
  }
}


/**
 * @brief ★ 核心: 瞄准计算 ★
 *
 * 算法流程:
 *   1. 确定延迟时间（高速/低速目标不同）
 *   2. 预测延迟时间后的目标位置
 *   3. 选可打击的装甲板
 *   4. 解弹道方程 → 飞行时间
 *   5. 用飞行时间回去更新预测 → 迭代直到飞行时间收敛
 *   6. 计算 yaw/pitch 控制角
 *
 * @param targets      跟踪目标列表（取第一个）
 * @param timestamp    帧时间戳
 * @param bullet_speed 弹速(m/s)
 * @param to_now       是否补偿当前时刻到现在的延迟
 * @return             [是否有效, 是否开火, yaw角, pitch角]
 */
io::Command Aimer::aim(
  std::list<Target> targets, std::chrono::steady_clock::time_point timestamp,
  double bullet_speed, bool to_now)
{
  if (targets.empty()) return {false, false, 0, 0};
  auto target = targets.front();

  auto ekf = target.ekf();

  // ★ 步骤1: 选延迟时间
  // 目标角速度 > decision_speed → "高速" → 用大一点的提前量
  double delay_time =
    target.ekf_x()[7] > decision_speed_ ? high_speed_delay_time_ : low_speed_delay_time_;

  // 弹速太低（<14m/s）→ 强制用23m/s（避免弹道计算发散）
  if (bullet_speed < 14) bullet_speed = 23;

  // ★ 步骤2: 补偿延迟
  // 为什么需要补偿?
  //   YOLO检测 + EKF跟踪 花了不少时间（几ms到几十ms）
  //   加上子弹飞行需要的提前量 delay_time
  //   所以瞄准的不是当前看到的位置，而是"未来某时刻"的位置
  auto future = timestamp;
  if (to_now) {
    double dt = tools::delta_time(std::chrono::steady_clock::now(), timestamp) + delay_time;
    future += std::chrono::microseconds(int(dt * 1e6));
    target.predict(future);   // EKF预测: 目标在future时刻应该在的位置
  } else {
    auto dt = 0.005 + delay_time;  // 检测+瞄准耗时约5ms + 延迟
    future += std::chrono::microseconds(int(dt * 1e6));
    target.predict(future);
  }

  // ★ 步骤3: 选择一个可打击的装甲板
  auto aim_point0 = choose_aim_point(target);
  debug_aim_point = aim_point0;
  if (!aim_point0.valid) {
    return {false, false, 0, 0};
  }

  // ★ 步骤4: 解弹道方程
  // 已知: 弹速、水平距离、高度差
  // 输出: 飞行时间 + 需要的仰角
  Eigen::Vector3d xyz0 = aim_point0.xyza.head(3);
  auto d0 = std::sqrt(xyz0[0] * xyz0[0] + xyz0[1] * xyz0[1]);  // 水平距离
  tools::Trajectory trajectory0(bullet_speed, d0, xyz0[2]);
  if (trajectory0.unsolvable) {
    // 弹道无解（目标太远/太高/弹速不够）
    tools::logger()->debug(
      "[Aimer] Unsolvable trajectory0: {:.2f} {:.2f} {:.2f}", bullet_speed, d0, xyz0[2]);
    debug_aim_point.valid = false;
    return {false, false, 0, 0};
  }

  // ★ 步骤5: 迭代求解（弹道和运动相互依赖）
  // 问题: 你算的飞行时间 δt 决定了你瞄的位置，
  //       而你瞄的位置又影响了实际需要的 δt
  // 解决: 迭代! 用上一个δt预测位置→解弹道得新δt→再用新δt预测→...
  //       直到δt不再变化（收敛）
  bool converged = false;
  double prev_fly_time = trajectory0.fly_time;
  tools::Trajectory current_traj = trajectory0;
  std::vector<Target> iteration_target(10, target);

  for (int iter = 0; iter < 10; ++iter) {
    auto predict_time = future + std::chrono::microseconds(static_cast<int>(prev_fly_time * 1e6));
    iteration_target[iter].predict(predict_time);

    auto aim_point = choose_aim_point(iteration_target[iter]);
    debug_aim_point = aim_point;
    if (!aim_point.valid) return {false, false, 0, 0};

    Eigen::Vector3d xyz = aim_point.xyza.head(3);
    double d = std::sqrt(xyz.x() * xyz.x() + xyz.y() * xyz.y());
    current_traj = tools::Trajectory(bullet_speed, d, xyz.z());

    if (current_traj.unsolvable) {
      tools::logger()->debug(
        "[Aimer] Unsolvable trajectory in iter {}: speed={:.2f}, d={:.2f}, z={:.2f}",
        iter + 1, bullet_speed, d, xyz.z());
      debug_aim_point.valid = false;
      return {false, false, 0, 0};
    }

    if (std::abs(current_traj.fly_time - prev_fly_time) < 0.001) {
      converged = true;  // 收敛了!
      break;
    }
    prev_fly_time = current_traj.fly_time;
  }

  // ★ 步骤6: 计算最终控制角
  Eigen::Vector3d final_xyz = debug_aim_point.xyza.head(3);
  double yaw   = std::atan2(final_xyz.y(), final_xyz.x()) + yaw_offset_;
  double pitch = -(current_traj.pitch + pitch_offset_);  // 负号: 世界坐标系下pitch向上为负
  return {true, false, yaw, pitch};
}


/**
 * @brief 瞄准计算（带左右开火模式选择）
 */
io::Command Aimer::aim(
  std::list<Target> targets, std::chrono::steady_clock::time_point timestamp,
  double bullet_speed, io::ShootMode shoot_mode, bool to_now)
{
  double yaw_offset;
  if (shoot_mode == io::left_shoot && left_yaw_offset_.has_value())
    yaw_offset = left_yaw_offset_.value();
  else if (shoot_mode == io::right_shoot && right_yaw_offset_.has_value())
    yaw_offset = right_yaw_offset_.value();
  else
    yaw_offset = yaw_offset_;

  auto command = aim(targets, timestamp, bullet_speed, to_now);
  command.yaw = command.yaw - yaw_offset_ + yaw_offset;
  return command;
}


/**
 * @brief ★ 选择瞄准的装甲板 ★
 *
 * 当目标旋转（小陀螺）时，一辆车有多个装甲板轮番对着你。
 * 这个函数决定打哪一个。
 *
 * 策略:
 *   1. 非小陀螺、非前哨站（转速<2rad/s）:
 *      - 选离车中心最近的装甲板
 *      - 锁定模式: 当两个都差不多时，锁住一个，防止来回切
 *
 *   2. 小陀螺（转速≥2rad/s）:
 *      - 选"正在朝向你转"的那个（coming_angle内）
 *      - 不选"正在离开你"的（leaving_angle内）
 *
 *   3. 前哨站（固定不动，但装甲板会转）:
 *      - 特殊的 coming/leaving 角度
 */
AimPoint Aimer::choose_aim_point(const Target & target)
{
  Eigen::VectorXd ekf_x = target.ekf_x();
  std::vector<Eigen::Vector4d> armor_xyza_list = target.armor_xyza_list();
  auto armor_num = armor_xyza_list.size();

  // 如果只有当前装甲板已知（没发生跳变），直接用它
  if (!target.jumped) return {true, armor_xyza_list[0]};

  // 整车旋转中心的世界坐标 yaw 角
  auto center_yaw = std::atan2(ekf_x[2], ekf_x[0]);

  // 计算每个装甲板相对于中心的偏差角
  std::vector<double> delta_angle_list;
  for (int i = 0; i < armor_num; i++) {
    auto delta_angle = tools::limit_rad(armor_xyza_list[i][3] - center_yaw);
    delta_angle_list.emplace_back(delta_angle);
  }

  // ─── 非小陀螺: 简化选择 ───
  if (std::abs(target.ekf_x()[8]) <= 2 && target.name != ArmorName::outpost) {
    // 过滤: 只保留射击角度在 ±60° 内的装甲板
    std::vector<int> id_list;
    for (int i = 0; i < armor_num; i++) {
      if (std::abs(delta_angle_list[i]) > 60 / 57.3) continue;
      id_list.push_back(i);
    }

    if (id_list.empty()) return {false, armor_xyza_list[0]};

    // ★ 锁定模式: 当两个装甲板都在 ±60° 内，锁住一个
    if (id_list.size() > 1) {
      int id0 = id_list[0], id1 = id_list[1];

      // 还没锁定 → 选 delta_angle 小的那个
      if (lock_id_ != id0 && lock_id_ != id1)
        lock_id_ =
          (std::abs(delta_angle_list[id0]) < std::abs(delta_angle_list[id1])) ? id0 : id1;

      return {true, armor_xyza_list[lock_id_]};
    }

    // 只有一个可选 → 解锁
    lock_id_ = -1;
    return {true, armor_xyza_list[id_list[0]]};
  }

  // ─── 小陀螺: 选"正在朝向你"的装甲板 ───
  // 逻辑: 旋转的车上，一个装甲板出现（转过来），另一个消失（转过去）
  // 显然正在出现的更容易打中
  double coming_angle, leaving_angle;
  if (target.name == ArmorName::outpost) {
    coming_angle = 70 / 57.3;
    leaving_angle = 30 / 57.3;
  } else {
    coming_angle = comming_angle_;
    leaving_angle = leaving_angle_;
  }

  for (int i = 0; i < armor_num; i++) {
    if (std::abs(delta_angle_list[i]) > coming_angle) continue;  // 角度太大，打不到

    // 转速 > 0 → 逆时针转 → 左侧的装甲板在"出现"
    if (ekf_x[7] > 0 && delta_angle_list[i] < leaving_angle) return {true, armor_xyza_list[i]};

    // 转速 < 0 → 顺时针转 → 右侧的装甲板在"出现"
    if (ekf_x[7] < 0 && delta_angle_list[i] > -leaving_angle) return {true, armor_xyza_list[i]};
  }

  return {false, armor_xyza_list[0]};
}

}  // namespace auto_aim
