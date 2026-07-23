/**
 * @file yolo.cpp
 * @brief YOLO 检测器外壳 —— 根据 YAML 配置选择 YOLOv5/v8/v11
 *
 * 和 camera.cpp 一样是"工厂模式"。
 * YAML 里写 yolo_name: "yolov5" 就用 YOLOv5，写 "yolov8" 就用 YOLOv8。
 *
 * 你们的模型文件放在:
 *   assets/yolov5*.onnx
 *   assets/yolov8*.onnx
 *   等等
 *
 * YAML 示例:
 *   yolo_name: "yolov5"
 *   model_path: "assets/yolov5m.onnx"
 */

#include "yolo.hpp"

#include <yaml-cpp/yaml.h>

#include "yolos/yolo11.hpp"
#include "yolos/yolov5.hpp"
#include "yolos/yolov8.hpp"

namespace auto_aim
{
/**
 * @brief 构造函数: 读 YAML 选 YOLO 版本
 */
YOLO::YOLO(const std::string & config_path, bool debug)
{
  auto yaml = YAML::LoadFile(config_path);
  auto yolo_name = yaml["yolo_name"].as<std::string>();

  // YOLOv8: 平衡精度和速度，是目前的主流
  if (yolo_name == "yolov8") {
    yolo_ = std::make_unique<YOLOV8>(config_path, debug);
  }

  // YOLO11: 最新版本，精度更高但稍慢
  else if (yolo_name == "yolo11") {
    yolo_ = std::make_unique<YOLO11>(config_path, debug);
  }

  // YOLOv5: 经典版本，最成熟稳定
  else if (yolo_name == "yolov5") {
    yolo_ = std::make_unique<YOLOV5>(config_path, debug);
  }

  else {
    throw std::runtime_error("Unknown yolo name: " + yolo_name + "!");
  }
}


/**
 * @brief 检测图像中的所有装甲板
 *
 * 用法:
 * @code
 *   auto_aim::YOLO yolo(config_path);
 *   auto armors = yolo.detect(img);   // 返回所有检测到的装甲板
 * @endcode
 *
 * 每个 Armor 对象包含:
 *   - points[4]: 4个角点的像素坐标（用于solvePnP）
 *   - center:    装甲板中心的像素坐标
 *   - type:      大装甲板 / 小装甲板
 *   - name:      编号 (1/2/3/4/5/哨兵/前哨站/基地)
 *   - color:     红色 / 蓝色
 *   - confidence: 检测置信度
 */
std::list<Armor> YOLO::detect(const cv::Mat & img, int frame_count)
{
  return yolo_->detect(img, frame_count);  // 直接转发给底层YOLO
}

std::list<Armor> YOLO::postprocess(
  double scale, cv::Mat & output, const cv::Mat & bgr_img, int frame_count)
{
  return yolo_->postprocess(scale, output, bgr_img, frame_count);
}

}  // namespace auto_aim
