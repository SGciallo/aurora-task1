/**
 * @file camera.cpp
 * @brief 相机驱动外壳——读取 YAML 配置，自动选择对应的相机驱动
 *
 * 支持的相机：
 *   - "galaxy"    → 大恒 Galaxy（你们的工业相机，USB3.0）
 *   - "hikrobot"  → 海康机器人
 *   - "mindvision" → 迈德威视
 *
 * 工作原理：
 *   1. 读取 YAML 里的 camera_name 字段
 *   2. 根据名字 new 对应的相机对象
 *   3. 之后 read() 直接转发给那个对象
 */

#include "camera.hpp"

#include <stdexcept>

// 三种工业相机的底层驱动（头文件里是各自的类定义）
#include "galaxy/galaxy.hpp"
#include "hikrobot/hikrobot.hpp"
#include "mindvision/mindvision.hpp"

#include "tools/yaml.hpp"

namespace io {

/**
 * @brief 构造函数：根据 YAML 配置创建对应的相机
 *
 * 从 YAML 中读取：
 *   - camera_name: 相机型号（"galaxy" / "hikrobot" / "mindvision"）
 *   - exposure_ms: 曝光时间（毫秒，越小画面越暗但拖影越少）
 *   - gain:        增益（信号放大倍数，调大会亮但噪点多）
 *   - gamma:       伽马矫正（仅 MindVision 用）
 *   - vid_pid:     USB 设备的 Vendor ID 和 Product ID
 */
Camera::Camera(const std::string &config_path) {
  auto yaml = tools::load(config_path);
  auto camera_name = tools::read<std::string>(yaml, "camera_name");
  auto exposure_ms = tools::read<double>(yaml, "exposure_ms");

  if (camera_name == "mindvision") {
    auto gamma = tools::read<double>(yaml, "gamma");
    auto vid_pid = tools::read<std::string>(yaml, "vid_pid");
    camera_ = std::make_unique<MindVision>(exposure_ms, gamma, vid_pid);
  }

  else if (camera_name == "hikrobot") {
    auto gain = tools::read<double>(yaml, "gain");
    auto vid_pid = tools::read<std::string>(yaml, "vid_pid");
    camera_ = std::make_unique<HikRobot>(exposure_ms, gain, vid_pid);
  }

  // ★ 你们用的就是这个分支 —— 大恒 Galaxy 相机
  else if (camera_name == "galaxy") {
    auto gain = tools::read<double>(yaml, "gain");
    auto vid_pid = tools::read<std::string>(yaml, "vid_pid");
    camera_ = std::make_unique<Galaxy>(exposure_ms, gain, vid_pid);
  }

  // 名字不在已知列表里 → 直接报错退出
  else {
    throw std::runtime_error("Unknow camera_name: " + camera_name + "!");
  }
}

/**
 * @brief 读一帧画面（直接转发给底层相机驱动）
 *
 * @param img       [输出] BGR 三通道彩色图像（cv::Mat）
 * @param timestamp [输出] 该帧被采集时的精确时间戳
 *
 * 注意：read() 会阻塞，直到相机采集到新一帧为止。
 * 相机内部有一个独立的"采图线程"持续不断地从硬件抓帧，
 * read() 只是从缓冲区取最新一帧。
 */
void Camera::read(cv::Mat &img,
                  std::chrono::steady_clock::time_point &timestamp) {
  camera_->read(img, timestamp);
}

} // namespace io
