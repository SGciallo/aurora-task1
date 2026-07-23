#!/usr/bin/env python3
"""
从视频中均匀抽帧，用于 YOLO 数据集采集

用法: python3 tools/extract_frames.py <视频路径> <输出目录> [目标帧数]

例:   python3 tools/extract_frames.py video.mp4 /home/sg/下载/yolo_dataset/images 500
"""

import sys
import os
import cv2

def main():
    if len(sys.argv) < 3:
        print("用法: python3 extract_frames.py <视频路径> <输出目录> [目标帧数]")
        sys.exit(1)

    video_path = sys.argv[1]
    output_dir = sys.argv[2]
    target_count = int(sys.argv[3]) if len(sys.argv) >= 4 else 500

    cap = cv2.VideoCapture(video_path)
    if not cap.isOpened():
        print(f"错误：无法打开视频 {video_path}")
        sys.exit(1)

    total_frames = int(cap.get(cv2.CAP_PROP_FRAME_COUNT))
    fps = cap.get(cv2.CAP_PROP_FPS)

    print(f"视频信息: {total_frames} 帧, {fps:.1f} fps, {total_frames/fps:.1f} 秒")
    print(f"目标抽帧: {target_count} 张")

    # 计算抽帧间隔
    interval = max(1, total_frames // target_count)
    actual_count = total_frames // interval
    print(f"每 {interval} 帧取一张, 预计产出 {actual_count} 张")

    os.makedirs(output_dir, exist_ok=True)

    saved = 0
    frame_idx = 0

    while True:
        ret, frame = cap.read()
        if not ret:
            break

        if frame_idx % interval == 0:
            path = os.path.join(output_dir, f"{saved:05d}.jpg")
            cv2.imwrite(path, frame)
            saved += 1

            if saved % 50 == 0:
                print(f"  进度: {saved}/{actual_count}")

        frame_idx += 1

    cap.release()
    print(f"完成! 共抽 {saved} 张 → {output_dir}")


if __name__ == "__main__":
    main()
