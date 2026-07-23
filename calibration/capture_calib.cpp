/**
 * @file capture_calib.cpp
 * @brief 简化版标定采图 —— 不需要 CAN/IMU，纯拍标定板照片
 *
 * 用于小云台的内参标定。按 S 保存当前帧，按 Q 退出。
 * 对标定板要求：10列×7行圆点阵列，圆点间距 40mm
 *
 * 用法:
 *   ./capture_calib configs/calibration.yaml assets/calib_imgs
 *
 * 采完图后运行:
 *   ./calibrate_camera configs/calibration.yaml assets/calib_imgs
 */

#include <fmt/core.h>

#include <filesystem>
#include <opencv2/opencv.hpp>

#include "io/camera.hpp"         // 大恒 Galaxy 相机
#include "tools/img_tools.hpp"
#include "tools/logger.hpp"

const std::string keys =
  "{help h usage ?  |                          | 输出命令行参数说明}"
  "{@config-path    | configs/calibration.yaml | yaml配置文件路径 }"
  "{output-folder o |   assets/calib_imgs      | 输出文件夹路径   }";

int main(int argc, char * argv[])
{
  cv::CommandLineParser cli(argc, argv, keys);
  if (cli.has("help")) {
    cli.printMessage();
    return 0;
  }
  auto config_path  = cli.get<std::string>(0);
  auto output_folder = cli.get<std::string>("output-folder");

  // 创建输出文件夹（如果不存在）
  std::filesystem::create_directories(output_folder);

  // 打开相机
  io::Camera camera(config_path);
  cv::Mat img;
  std::chrono::steady_clock::time_point timestamp;

  tools::logger()->info("标定采图程序启动");
  tools::logger()->info("操作说明:");
  tools::logger()->info("  S = 保存当前帧");
  tools::logger()->info("  Q = 退出");
  tools::logger()->info("提示: 尽量覆盖标定板的各个角度和位置（左倾、右倾、上仰、下俯、近、远）");

  int count = 0;

  while (true) {
    camera.read(img, timestamp);

    // 尝试检测标定板圆点（实时反馈，方便调整角度）
    auto display = img.clone();
    std::vector<cv::Point2f> centers;
    bool found = cv::findCirclesGrid(img, cv::Size(8, 5), centers,
                                      cv::CALIB_CB_SYMMETRIC_GRID);

    // 画检测结果：找到了画绿色线，没找到画红色提示
    if (found) {
      cv::drawChessboardCorners(display, cv::Size(8, 5), centers, true);
      tools::draw_text(display, "FOUND - Press S to save", cv::Point(20, 40), {0, 255, 0});
    } else {
      tools::draw_text(display, "NOT FOUND - Adjust board position", cv::Point(20, 40), {0, 0, 255});
    }

    // 显示已保存张数
    tools::draw_text(display, fmt::format("Saved: {}", count), cv::Point(20, 80), {255, 255, 0});

    cv::resize(display, display, {}, 0.5, 0.5);
    cv::imshow("Calibration Capture", display);

    auto key = cv::waitKey(1);
    if (key == 'q' || key == 'Q') break;

    if ((key == 's' || key == 'S') && found) {
      count++;
      auto img_path = fmt::format("{}/{}.jpg", output_folder, count);
      cv::imwrite(img_path, img);
      tools::logger()->info("[{}] 已保存: {}", count, img_path);
    }
  }

  tools::logger()->info("采图结束，共保存 {} 张", count);
  tools::logger()->info("下一步: ./calibrate_camera {} {}", config_path, output_folder);

  return 0;
}
