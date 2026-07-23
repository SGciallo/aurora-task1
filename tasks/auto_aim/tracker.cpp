/**
 * @file tracker.cpp
 * @brief 目标跟踪器 —— 管理"哪个装甲板是我们正在打的目标"
 *
 * ┌─────────────────────────────────────────────────────────────┐
 * │                   跟踪器做了什么                           │
 * │                                                           │
 * │  每帧:                                                    │
 * │    YOLO找到的所有装甲板 → 过滤敌我颜色 → 按优先级排序        │
 * │      → 如果丢失: 选一个当新目标                            │
 * │      → 如果跟踪: 用EKF预测+更新当前目标                     │
 * │      → 状态机决定当前状态                                  │
 * │                                                           │
 * │  状态机:                                                  │
 * │    lost → detecting → tracking → temp_lost → lost         │
 * │    (丢失)  (检测中)   (跟踪中)   (暂丢)      (丢失)       │
 * └─────────────────────────────────────────────────────────────┘
 *
 * 关键概念:
 *   - EKF (扩展卡尔曼滤波): 预测目标下一步在哪，平滑观测噪声
 *   - 状态机: 防止目标跳变（不会一帧丢失就切换目标）
 *   - 装甲板优先级: 打最危险/最近的敌人
 */

#include "tracker.hpp"

#include <yaml-cpp/yaml.h>

#include <tuple>

#include "tools/logger.hpp"
#include "tools/math_tools.hpp"

namespace auto_aim
{

/**
 * @brief 构造函数：加载跟踪器参数
 *
 * 关键参数（来自 YAML）:
 *   - enemy_color:        敌方颜色 ("red" 或 "blue")
 *   - min_detect_count:   连续检测多少帧才确认跟踪（默认5）
 *   - max_temp_lost_count: 暂时丢失多少帧后放弃（默认25）
 *   - outpost_max_temp_lost_count: 前哨站专用（前哨站视野受限，宽容度更大）
 */
Tracker::Tracker(const std::string & config_path, Solver & solver)
: solver_{solver},
  detect_count_(0),                           // 当前连续检测帧数
  temp_lost_count_(0),                        // 当前连续丢失帧数
  state_{"lost"},                             // 初始状态: 丢失
  pre_state_{"lost"},                         // 上一帧状态
  last_timestamp_(std::chrono::steady_clock::now()),
  omni_target_priority_{ArmorPriority::fifth} // 全景相机目标优先级
{
  auto yaml = YAML::LoadFile(config_path);
  enemy_color_ = (yaml["enemy_color"].as<std::string>() == "red") ? Color::red : Color::blue;
  min_detect_count_           = yaml["min_detect_count"].as<int>();
  max_temp_lost_count_        = yaml["max_temp_lost_count"].as<int>();
  outpost_max_temp_lost_count_ = yaml["outpost_max_temp_lost_count"].as<int>();
  normal_temp_lost_count_     = max_temp_lost_count_;
}


std::string Tracker::state() const { return state_; }


/**
 * @brief ★ 核心函数：跟踪管道（普通自瞄版本）
 *
 * 每帧调用一次，处理流程:
 *   1. 过滤敌方颜色
 *   2. 按优先级排序（危险程度 > 画面中心距离）
 *   3. 根据当前状态选择: 选新目标(set_target) 还是 更新目标(update_target)
 *   4. 状态机更新
 *   5. 发散检测（EKF跑飞了就放弃）
 *
 * @param armors YOLO检测到的所有装甲板（在此函数内会被修改排序/删除）
 * @param t      当前帧的时间戳
 * @return       跟踪目标列表（空表示没有目标）
 */
std::list<Target> Tracker::track(
  std::list<Armor> & armors, std::chrono::steady_clock::time_point t, bool use_enemy_color)
{
  auto dt = tools::delta_time(t, last_timestamp_);
  last_timestamp_ = t;

  // 时间间隔过长（>0.1秒），可能相机掉线了 → 重置状态
  if (state_ != "lost" && dt > 0.1) {
    tools::logger()->warn("[Tracker] Large dt: {:.3f}s", dt);
    state_ = "lost";
  }

  // ★ 过滤：只保留敌方颜色的装甲板
  armors.remove_if([&](const auto_aim::Armor & a) { return a.color != enemy_color_; });

  // ★ 排序：先按离画面中心距离排序（离中心近的优先）
  armors.sort([](const Armor & a, const Armor & b) {
    cv::Point2f img_center(1440 / 2, 1080 / 2);  // TODO: 硬编码分辨率，应从YAML读
    auto distance_1 = cv::norm(a.center - img_center);
    auto distance_2 = cv::norm(b.center - img_center);
    return distance_1 < distance_2;
  });

  // ★ 再按优先级排序（数字越小优先级越高: 1-哨兵 > 3-英雄 > 4/5-步兵 > ...）
  // 用了stable_sort的特性: 同优先级保留中心距离排序
  armors.sort(
    [](const auto_aim::Armor & a, const auto_aim::Armor & b) { return a.priority < b.priority; });

  // ★ 根据当前状态决定策略
  bool found;
  if (state_ == "lost") {
    found = set_target(armors, t);          // 丢失 → 选新目标
  } else {
    found = update_target(armors, t);       // 跟踪中 → 用EKF预测+更新
  }

  state_machine(found);

  // ★ 发散检测: EKF的协方差爆炸了
  if (state_ != "lost" && target_.diverged()) {
    tools::logger()->debug("[Tracker] Target diverged!");
    state_ = "lost";
    return {};
  }

  // ★ NIS检测: 卡尔曼滤波的"新息"统计量异常(观测和预测不一致)
  // NIS = Normalized Innovation Squared，衡量滤波器是否还在正常工作
  if (
    std::accumulate(
      target_.ekf().recent_nis_failures.begin(), target_.ekf().recent_nis_failures.end(), 0) >=
    (0.4 * target_.ekf().window_size)) {
    tools::logger()->debug("[Target] Bad Converge Found!");
    state_ = "lost";
    return {};
  }

  if (state_ == "lost") return {};

  std::list<Target> targets = {target_};
  return targets;
}


/**
 * @brief 跟踪管道（哨兵全景版本，多了全景相机切换逻辑）
 *
 * 和上面普通版的主要区别: 全景相机可以看到更多装甲板，
 * 当全景相机发现优先级更高的目标时，可以触发目标切换。
 */
std::tuple<omniperception::DetectionResult, std::list<Target>> Tracker::track(
  const std::vector<omniperception::DetectionResult> & detection_queue, std::list<Armor> & armors,
  std::chrono::steady_clock::time_point t, bool use_enemy_color)
{
  omniperception::DetectionResult switch_target{std::list<Armor>(), t, 0, 0};
  omniperception::DetectionResult temp_target{std::list<Armor>(), t, 0, 0};
  if (!detection_queue.empty()) {
    temp_target = detection_queue.front();
  }

  auto dt = tools::delta_time(t, last_timestamp_);
  last_timestamp_ = t;

  if (state_ != "lost" && dt > 0.1) {
    tools::logger()->warn("[Tracker] Large dt: {:.3f}s", dt);
    state_ = "lost";
  }

  armors.sort([](const Armor & a, const Armor & b) {
    cv::Point2f img_center(1440 / 2, 1080 / 2);
    auto distance_1 = cv::norm(a.center - img_center);
    auto distance_2 = cv::norm(b.center - img_center);
    return distance_1 < distance_2;
  });

  armors.sort([](const Armor & a, const Armor & b) { return a.priority < b.priority; });

  bool found;
  if (state_ == "lost") {
    found = set_target(armors, t);
  }

  // 主相机画面中出现优先级更高的装甲板 → 切换目标
  else if (state_ == "tracking" && !armors.empty() && armors.front().priority < target_.priority) {
    found = set_target(armors, t);
    tools::logger()->debug("auto_aim switch target to {}", ARMOR_NAMES[armors.front().name]);
  }

  // 全景相机画面中出现更高优先级 → 切换目标
  else if (
    state_ == "tracking" && !temp_target.armors.empty() &&
    temp_target.armors.front().priority < target_.priority && target_.convergened()) {
    state_ = "switching";
    switch_target = omniperception::DetectionResult{
      temp_target.armors, t, temp_target.delta_yaw, temp_target.delta_pitch};
    omni_target_priority_ = temp_target.armors.front().priority;
    found = false;
    tools::logger()->debug("omniperception find higher priority target");
  }

  else if (state_ == "switching") {
    found = !armors.empty() && armors.front().priority == omni_target_priority_;
  }

  else if (state_ == "detecting" && pre_state_ == "switching") {
    found = set_target(armors, t);
  }

  else {
    found = update_target(armors, t);
  }

  pre_state_ = state_;
  state_machine(found);

  if (state_ != "lost" && target_.diverged()) {
    tools::logger()->debug("[Tracker] Target diverged!");
    state_ = "lost";
    return {switch_target, {}};
  }

  if (state_ == "lost") return {switch_target, {}};

  std::list<Target> targets = {target_};
  return {switch_target, targets};
}


/**
 * @brief 跟踪状态机 —— 管理目标的生命周期
 *
 * 状态转换图:
 *
 *                   ┌──────────────────────────────────┐
 *                   │                                  │
 *    ┌─── 发现目标 → │ lost ──(检测到)→ detecting ────(连续n帧)→ tracking
 *    │              │  ↑                    │ 1帧丢失      ↓ 1帧丢失
 *    │              │  └────(超时)──────────┘            temp_lost
 *    │              │                       ↑              ↓ 超时(多帧)
 *    │              └─────────────── switching ────────────┘
 *
 * @param found 当前帧是否匹配到了目标
 */
void Tracker::state_machine(bool found)
{
  if (state_ == "lost") {
    if (!found) return;                           // 没目标 → 保持丢失

    state_ = "detecting";                         // 有目标 → 进入检测状态
    detect_count_ = 1;
  }

  else if (state_ == "detecting") {
    if (found) {
      detect_count_++;
      if (detect_count_ >= min_detect_count_)     // 连续N帧都检测到
        state_ = "tracking";                      // → 确认跟踪
    } else {
      detect_count_ = 0;
      state_ = "lost";                            // 断了 → 回丢失
    }
  }

  else if (state_ == "tracking") {
    if (found) return;                            // 一切正常 → 继续跟踪

    temp_lost_count_ = 1;
    state_ = "temp_lost";                         // 丢了一帧 → 进入暂丢
  }

  else if (state_ == "switching") {
    if (found) {
      state_ = "detecting";                       // 全景切目标成功 → 重新检测
    } else {
      temp_lost_count_++;
      if (temp_lost_count_ > 200) state_ = "lost"; // 超时 → 放弃
    }
  }

  else if (state_ == "temp_lost") {
    if (found) {
      state_ = "tracking";                        // 又找到了 → 恢复跟踪
    } else {
      temp_lost_count_++;
      // 前哨站丢失容忍度更大（因为前哨站移动慢但视野死角多）
      if (target_.name == ArmorName::outpost)
        max_temp_lost_count_ = outpost_max_temp_lost_count_;
      else
        max_temp_lost_count_ = normal_temp_lost_count_;

      if (temp_lost_count_ > max_temp_lost_count_)
        state_ = "lost";                          // 超时 → 放弃
    }
  }
}


/**
 * @brief 选新目标: 从检测列表中选一个装甲板作为跟踪目标
 *
 * 流程: 取优先级最高的装甲板 → solvePnP解算 → 初始化EKF滤波器
 *
 * 不同兵种的EKF初始协方差不同（根据运动特性调整）:
 *   - 平衡步兵: yaw/roll/pitch 方差大（因为会飞坡跳）
 *   - 前哨站:   静止目标，位置方差小但初始化宽容
 *   - 基地:     完全静止，yaw_vel/ry_vel初始化为0
 *   - 普通步兵: 默认参数
 *
 * @return 是否成功设定了目标
 */
bool Tracker::set_target(std::list<Armor> & armors, std::chrono::steady_clock::time_point t)
{
  if (armors.empty()) return false;

  auto & armor = armors.front();
  solver_.solve(armor);   // 先对第一个装甲板做 PnP 解算

  auto is_balance = (armor.type == ArmorType::big) &&
                    (armor.name == ArmorName::three || armor.name == ArmorName::four ||
                     armor.name == ArmorName::five);

  // EKF init_diagonal 含义（11维状态向量）:
  // [x, y, z, yaw, vx, vy, vz, vyaw, r, vz, v_r]
  //  位置  角度  速度  角速度 半径 径向速度
  // 方差越大 → EKF 越不相信初始值，越快收敛但也越抖
  if (is_balance) {
    Eigen::VectorXd P0_dig{{1, 64, 1, 64, 1, 64, 0.4, 100, 1, 1, 1}};
    target_ = Target(armor, t, 0.2, 2, P0_dig);       // 平衡步兵
  }

  else if (armor.name == ArmorName::outpost) {
    Eigen::VectorXd P0_dig{{1, 64, 1, 64, 1, 81, 0.4, 100, 1e-4, 0, 0}};
    target_ = Target(armor, t, 0.2765, 3, P0_dig);    // 前哨站 (静止)
  }

  else if (armor.name == ArmorName::base) {
    Eigen::VectorXd P0_dig{{1, 64, 1, 64, 1, 64, 0.4, 100, 1e-4, 0, 0}};
    target_ = Target(armor, t, 0.3205, 3, P0_dig);    // 基地 (完全静止)
  }

  else {
    Eigen::VectorXd P0_dig{{1, 64, 1, 64, 1, 64, 0.4, 100, 1, 1, 1}};
    target_ = Target(armor, t, 0.2, 4, P0_dig);       // 普通步兵
  }

  return true;
}


/**
 * @brief 更新目标: 用新一帧的检测结果更新EKF滤波器
 *
 * 流程:
 *   1. 用EKF预测目标当前应在的位置（基于上一帧的状态+运动模型）
 *   2. 在armors中找和当前目标同名同类型的装甲板
 *   3. 用找到的装甲板观测值更新EKF
 *
 * @return 是否找到了匹配的装甲板
 */
bool Tracker::update_target(std::list<Armor> & armors, std::chrono::steady_clock::time_point t)
{
  target_.predict(t);   // ★ EKF先验预测: "目标应该在这里"

  // 找匹配的装甲板（同名 + 同类型）
  int found_count = 0;
  double min_x = 1e10;  // 画面最左侧
  for (const auto & armor : armors) {
    if (armor.name != target_.name || armor.type != target_.armor_type) continue;
    found_count++;
    min_x = armor.center.x < min_x ? armor.center.x : min_x;
  }

  if (found_count == 0) return false;   // 没找到 → 本帧丢失

  // 对匹配的装甲板做 PnP 解算，然后用观测值更新 EKF
  for (auto & armor : armors) {
    if (armor.name != target_.name || armor.type != target_.armor_type)
      continue;

    solver_.solve(armor);              // PnP 解算
    target_.update(armor);             // ★ EKF观测更新: "实际看到目标在这里"
  }

  return true;
}

}  // namespace auto_aim
