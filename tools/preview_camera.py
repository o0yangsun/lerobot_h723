#!/usr/bin/env python
"""在 Ubuntu 桌面上实时预览摄像头 —— 用来给镜头对焦 / 调构图。

窗口里除了画面，还会叠两个数：
  · fps        实测帧率（相机本身没问题的话应接近你请求的值）
  · 清晰度     **拉普拉斯方差**，越大越锐利 ⇒ 对焦时慢慢转镜头，让这个数尽可能大
               （旁边同时显示"本次最佳"，方便你来回比对找到峰值）

按键：
  s   存一张快照到桌面（文件名带时间戳）
  f   冻结 / 解冻画面（方便细看）
  q 或 ESC   退出（退出时会打印本次最佳清晰度）

★ 必须在**有图形界面的机器上、用你自己的终端**跑（SSH 里没有 DISPLAY，会报错）：
    source ~/Desktop/h723_lerobot/.venv/bin/activate
    python ~/Desktop/h723_lerobot/lerobot_h723/tools/preview_camera.py --source 0

不想用 python 也可以（ffmpeg 装了就有 ffplay）：
    ffplay -f v4l2 -input_format mjpeg -video_size 640x480 -i /dev/video0
"""

from __future__ import annotations

import argparse
import datetime
import os
import sys
import time

import cv2
import numpy as np


def to_source(s: str) -> int | str:
    """'0' -> 0（索引）；'/dev/video0' -> 原样（路径）。"""
    s = s.strip()
    try:
        return int(s)
    except ValueError:
        return s


def main() -> int:
    ap = argparse.ArgumentParser(description="摄像头实时预览 + 对焦辅助")
    ap.add_argument("--source", default="0", help="整数索引(0) 或设备路径(/dev/video0)")
    ap.add_argument("--width", type=int, default=640)
    ap.add_argument("--height", type=int, default=480)
    ap.add_argument("--fps", type=int, default=30)
    ap.add_argument("--fourcc", default=None, help="例如 MJPG / YUYV；不给我就不设")
    ap.add_argument("--snapshot-dir", default=os.path.expanduser("~/Desktop"),
                    help="快照存哪，默认桌面")
    args = ap.parse_args()

    if not os.environ.get("DISPLAY") and sys.platform.startswith("linux"):
        print("❌ 没有 DISPLAY —— 这条命令要在 Ubuntu 的图形桌面终端里跑，不能在 SSH 里跑。")
        print("   如果你确实在桌面上，试一下： export DISPLAY=:0")
        return 2

    src = to_source(args.source)
    cap = cv2.VideoCapture(src)
    if args.fourcc:
        cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*args.fourcc))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, args.width)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, args.height)
    cap.set(cv2.CAP_PROP_FPS, args.fps)
    if not cap.isOpened():
        print(f"❌ 打不开 {src}（不在 video 组 / 被占用 / 索引不对）")
        return 1

    w = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
    h = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
    print(f"已打开 {src}   实际 {w}x{h}")
    print("按键：s=存快照  f=冻结  q/ESC=退出     对焦看【清晰度】这个数，越大越锐")

    win = f"camera preview - {src}"
    frozen: np.ndarray | None = None
    best = 0.0
    best_at = ""
    t0 = time.perf_counter()
    n = 0
    fps_show = 0.0
    lap = 0.0

    while True:
        if frozen is None:
            ok, frame = cap.read()
            if not ok:
                print("⚠️ 这一帧读失败，继续重试……")
                time.sleep(0.05)
                continue
            gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
            lap = float(cv2.Laplacian(gray, cv2.CV_64F).var())
            n += 1
            dt = time.perf_counter() - t0
            if dt >= 0.5:
                fps_show = n / dt
                t0, n = time.perf_counter(), 0
            if lap > best:
                best, best_at = lap, datetime.datetime.now().strftime("%H:%M:%S")
            show = frame
        else:
            show = frozen

        canvas = show.copy()
        lines = [
            f"fps {fps_show:5.1f}   {w}x{h}",
            f"qingxidu (Laplacian var): {lap:8.1f}",
            f"best: {best:8.1f}  @{best_at}",
        ]
        if frozen is not None:
            lines.append("FROZEN")
        for i, txt in enumerate(lines):
            cv2.putText(canvas, txt, (10, 24 + 22 * i), cv2.FONT_HERSHEY_SIMPLEX,
                        0.6, (0, 0, 0), 3, cv2.LINE_AA)
            cv2.putText(canvas, txt, (10, 24 + 22 * i), cv2.FONT_HERSHEY_SIMPLEX,
                        0.6, (255, 255, 255), 1, cv2.LINE_AA)

        cv2.imshow(win, canvas)
        key = cv2.waitKey(1) & 0xFF
        if key in (ord("q"), 27):
            break
        if key == ord("f"):
            frozen = None if frozen is not None else show.copy()
        if key == ord("s"):
            os.makedirs(args.snapshot_dir, exist_ok=True)
            p = os.path.join(
                args.snapshot_dir,
                "snap_" + datetime.datetime.now().strftime("%Y%m%d_%H%M%S") + ".png",
            )
            cv2.imwrite(p, show)
            print(f"  已保存 {p}")

    cap.release()
    cv2.destroyAllWindows()
    print(f"\n退出。本次最佳清晰度 = {best:.1f}（@{best_at}）")
    print("⇒ 对焦的目标就是让这个数停在峰值附近；@后面是它出现的时刻。")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
