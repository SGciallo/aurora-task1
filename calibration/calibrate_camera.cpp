/**
 * @file calibrate_camera.cpp
 * @brief 相机内参标定 —— 用标定板图片算出相机矩阵和畸变系数
 *
 * ┌─────────────────────────────────────────────────────────────┐
 * │                  原理（大白话版）                           │
 * │                                                           │
 * │  内参 = 相机自己的参数，比如：                              │
 * │    - 焦距(fx, fy): 镜头能把多远的物体投到传感器上           │
 * │    - 光心(cx, cy): 图像正中心在哪（不一定是像素中心）        │
 * │    - 畸变(k1,k2,p1,p2,k3): 镜头扭曲程度（广角镜头尤其明显） │
 * │                                                           │
 * │  怎么做:                                                   │
 * │   1. 拍N张标定板照片（不同的角度和距离）                    │
 * │   2. 检测每一张上的圆点位置（已知3D坐标 → 2D像素）          │
 * │   3. 最小化重投影误差，反推出 fx,fy,cx,cy,k1,k2,p1,p2      │
 * │                                                           │
 * │  结果写入 YAML 配置文件的 camera_matrix 和 distort_coeffs  │
 * └─────────────────────────────────────────────────────────────┘
 *
 * 前置步骤: 先运行 capture 程序采集标定图片
 * 后续步骤: 运行 calibrate_handeye 做手眼标定（外参）
 *
 * 用法:
 *   ./calibrate_camera configs/calibration.yaml assets/img_with_q
 */

#include <fmt/core.h>
#include <yaml-cpp/yaml.h>

#include <fstream>
#include <opencv2/opencv.hpp>

#include "tools/img_tools.hpp"

// 命令行参数
const std::string keys =
  "{help h usage ? |                          | 输出命令行参数说明}"
  "{config-path c  | configs/calibration.yaml | yaml配置文件路径 }"
  "{@input-folder  | assets/img_with_q        | 输入文件夹路径   }";

/**
 * @brief 生成标定板上所有圆点的3D坐标
 *
 * 标定板是 10列×7行 的对称圆点阵列:
 *   (0,0) (d,0)  (2d,0) ...  → 10列
 *   (0,d) (d,d)  (2d,d) ...  → 7行
 *
 * 所有点 Z=0（标定板平面）
 *
 * @param pattern_size     (cols, rows)
 * @param center_distance  相邻圆点圆心间距（毫米）
 * @return                 所有70个圆点的3D坐标
 */
std::vector<cv::Point3f> centers_3d(const cv::Size & pattern_size, const float center_distance)
{
  std::vector<cv::Point3f> centers_3d;

  for (int i = 0; i < pattern_size.height; i++)
    for (int j = 0; j < pattern_size.width; j++)
      centers_3d.push_back({j * center_distance, i * center_distance, 0});

  return centers_3d;
}


/**
 * @brief 从文件夹加载标定数据
 *
 * 读取 assets/img_with_q/ 下的:
 *   - 1.jpg, 2.jpg, ...  标定板照片（capture程序存的）
 *   - 1.txt, 2.txt, ...  拍照时云台的四元数（手眼标定用，这里不用）
 *
 * 对每张照片:
 *   1. cv::findCirclesGrid 找圆点圆心
 *   2. 如果识别成功 → 记录 3D点对应关系
 *   3. 显示识别结果，按任意键继续
 *
 * @param input_folder  图片文件夹路径
 * @param config_path   标定配置（含 pattern_cols/rows, center_distance_mm）
 * @param img_size      [输出] 图像分辨率
 * @param obj_points    [输出] 所有图片的3D点
 * @param img_points    [输出] 所有图片的2D圆心像素
 */
void load(
  const std::string & input_folder, const std::string & config_path, cv::Size & img_size,
  std::vector<std::vector<cv::Point3f>> & obj_points,
  std::vector<std::vector<cv::Point2f>> & img_points)
{
  auto yaml = YAML::LoadFile(config_path);
  auto pattern_cols = yaml["pattern_cols"].as<int>();
  auto pattern_rows = yaml["pattern_rows"].as<int>();
  auto center_distance_mm = yaml["center_distance_mm"].as<double>();
  cv::Size pattern_size(pattern_cols, pattern_rows);

  // 循环读取 1.jpg, 2.jpg, 3.jpg... 直到读不到为止
  for (int i = 1; true; i++) {
    auto img_path = fmt::format("{}/{}.jpg", input_folder, i);
    auto img = cv::imread(img_path);
    if (img.empty()) break;   // 读完了

    img_size = img.size();

    // 识别标定板上的圆点
    std::vector<cv::Point2f> centers_2d;
    auto success = cv::findCirclesGrid(img, pattern_size, centers_2d, cv::CALIB_CB_SYMMETRIC_GRID);

    // 显示识别结果（绿色圈=找到，红线=没找到）
    auto drawing = img.clone();
    cv::drawChessboardCorners(drawing, pattern_size, centers_2d, success);
    cv::resize(drawing, drawing, {}, 0.5, 0.5);
    cv::imshow("Press any to continue", drawing);
    cv::waitKey(0);

    fmt::print("[{}] {}\n", success ? "success" : "failure", img_path);
    if (!success) continue;   // 这张识别失败，跳过

    // 记录数据
    img_points.emplace_back(centers_2d);
    obj_points.emplace_back(centers_3d(pattern_size, center_distance_mm));
  }
}


/**
 * @brief 输出标定结果为 YAML 格式（方便复制到配置文件中）
 */
void print_yaml(const cv::Mat & camera_matrix, const cv::Mat & distort_coeffs, double error)
{
  YAML::Emitter result;
  std::vector<double> camera_matrix_data(
    camera_matrix.begin<double>(), camera_matrix.end<double>());
  std::vector<double> distort_coeffs_data(
    distort_coeffs.begin<double>(), distort_coeffs.end<double>());

  result << YAML::BeginMap;
  result << YAML::Comment(fmt::format("重投影误差: {:.4f}px", error));
  result << YAML::Key << "camera_matrix";
  result << YAML::Value << YAML::Flow << camera_matrix_data;
  result << YAML::Key << "distort_coeffs";
  result << YAML::Value << YAML::Flow << distort_coeffs_data;
  result << YAML::Newline;
  result << YAML::EndMap;

  fmt::print("\n{}\n", result.c_str());
}


int main(int argc, char * argv[])
{
  cv::CommandLineParser cli(argc, argv, keys);
  if (cli.has("help")) {
    cli.printMessage();
    return 0;
  }
  auto input_folder = cli.get<std::string>(0);
  auto config_path  = cli.get<std::string>("config-path");

  // ─── 加载数据 ───
  cv::Size img_size;
  std::vector<std::vector<cv::Point3f>> obj_points;  // 3D: 标定板上的真实位置
  std::vector<std::vector<cv::Point2f>> img_points;  // 2D: 图像上的像素位置
  load(input_folder, config_path, img_size, obj_points, img_points);

  // ─── 核心: OpenCV 内参标定 ───
  cv::Mat camera_matrix, distort_coeffs;
  std::vector<cv::Mat> rvecs, tvecs;

  // 迭代终止条件: 最多100次迭代，精度到机器epsilon
  auto criteria = cv::TermCriteria(cv::TermCriteria::COUNT + cv::TermCriteria::EPS, 100, DBL_EPSILON);

  // CALIB_FIX_K3: 固定K3=0，因为小视场角不需要5阶畸变（避免过拟合）
  cv::calibrateCamera(
    obj_points, img_points, img_size, camera_matrix, distort_coeffs,
    rvecs, tvecs, cv::CALIB_FIX_K3, criteria);

  // ─── 计算重投影误差 ───
  // 重投影误差 = 用算出来的参数逆推像素位置，和实际检测位置差多少
  // 好的标定结果: < 0.5px, 一般: < 1px, 差的: > 2px
  double error_sum = 0;
  size_t total_points = 0;
  for (size_t i = 0; i < obj_points.size(); i++) {
    std::vector<cv::Point2f> reprojected_points;
    cv::projectPoints(
      obj_points[i], rvecs[i], tvecs[i], camera_matrix, distort_coeffs, reprojected_points);

    total_points += reprojected_points.size();
    for (size_t j = 0; j < reprojected_points.size(); j++)
      error_sum += cv::norm(img_points[i][j] - reprojected_points[j]);
  }
  auto error = error_sum / total_points;

  // ─── 输出结果 ───
  // 将这里输出的 camera_matrix 和 distort_coeffs 复制到你的 YAML 配置文件
  print_yaml(camera_matrix, distort_coeffs, error);
}
