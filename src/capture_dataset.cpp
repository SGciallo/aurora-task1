/**
 * @brief 数据集采集工具 — 用云台相机自动拍照（带预览窗口）
 *
 * 用法: ./build/capture_dataset [输出目录] [间隔秒数] [数量]
 * 例:   ./build/capture_dataset /home/sg/下载/yolo_dataset/images 0.5 500
 */

#include <chrono>
#include <filesystem>
#include <opencv2/opencv.hpp>
#include <thread>

#include "io/camera.hpp"
#include "tools/exiter.hpp"
#include "tools/logger.hpp"

int main(int argc, char * argv[])
{
  std::string output_dir = "capture_output";
  double interval = 0.5;
  int max_count = 500;

  if (argc >= 2) output_dir = argv[1];
  if (argc >= 3) interval = std::stod(argv[2]);
  if (argc >= 4) max_count = std::stoi(argv[3]);

  std::filesystem::create_directories(output_dir);

  tools::Exiter exiter;
  tools::logger()->info("打开相机...");
  io::Camera camera("configs/sentry.yaml");
  tools::logger()->info(fmt::format(
    "开始采集: 每{:.1f}秒拍一张, 共{}张 → {}", interval, max_count, output_dir));

  cv::Mat img, display;
  std::chrono::steady_clock::time_point t;
  int count = 0;

  // 创建可缩放的窗口
  cv::namedWindow("Capture — 按Q退出", cv::WINDOW_NORMAL);
  cv::resizeWindow("Capture — 按Q退出", 1280, 1024);

  // 丢弃前 10 帧
  for (int i = 0; i < 10; i++) camera.read(img, t);

  auto last_capture = std::chrono::steady_clock::now();

  while (count < max_count && !exiter.exit()) {
    camera.read(img, t);

    // 画十字准星和进度
    cv::drawMarker(img, cv::Point(640, 512), {0, 255, 0}, cv::MARKER_CROSS, 30, 1);
    cv::putText(img, fmt::format("{}/{}", count, max_count),
                {10, 30}, cv::FONT_HERSHEY_SIMPLEX, 0.8, {0, 255, 0}, 2);
    cv::imshow("Capture — 按Q退出", img);
    int key = cv::waitKey(1);
    if (key == 'q' || key == 27) break;

    auto now = std::chrono::steady_clock::now();
    auto elapsed = std::chrono::duration<double>(now - last_capture).count();

    if (elapsed >= interval) {
      auto path = fmt::format("{}/{:05d}.jpg", output_dir, count);
      cv::imwrite(path, img);
      tools::logger()->info(fmt::format("[{}/{}] {}", count + 1, max_count, path));
      count++;
      last_capture = now;
    }
  }

  cv::destroyAllWindows();
  tools::logger()->info(fmt::format("采集完成! 共 {} 张 → {}", count, output_dir));
  return 0;
}
