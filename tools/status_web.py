#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""采集看板（只读）+ 可选的**双相机实时预览**。

    python tools/status_web.py                       # 只看板
    python tools/status_web.py --preview             # 看板 + 两路相机实时画面
    python tools/status_web.py --preview --rotate-wrist 180

两种来源，同一个页面
--------------------
· **录制中**：缩略图由录制进程（它持有相机）生成，
  见 `ArmH723Follower._register_camera_previews()`；
· **录制前**：用本脚本的 `--preview` 自己打开相机 —— 调相机位置时看这个最直观。

⚠️ 相机是**独占**的：开着 `--preview` 时录制会打不开相机。
   所以调完位置请 Ctrl+C 关掉它，再跑 `record_h723.py`。

⚠️ 只读：只有 `GET /`、`GET /status.json`、`GET /pv/<name>.jpg`，
   没有任何能驱动机械臂的接口。
"""

from __future__ import annotations

import argparse
import os
import re
import socket
import subprocess
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "src"))

from lerobot_arm_h723 import status  # noqa: E402


def port_holder(port: int) -> tuple[int, str] | None:
    """谁占着这个端口？返回 (pid, 命令行片段)，查不到就 None。

    为什么加这个：端口被占时原来只打印"可能已被占用"，还得自己去 `ss` 一遍。
    2026-10-22 用户就撞上了（上一轮留下的预览进程没退干净）。
    """
    try:
        out = subprocess.run(["ss", "-lntp"], capture_output=True, text=True, timeout=3).stdout
    except Exception:  # noqa: BLE001
        return None
    for line in out.splitlines():
        if f":{port} " not in line:
            continue
        m = re.search(r'users:\(\("([^"]+)",pid=(\d+)', line)
        if m:
            return int(m.group(2)), m.group(1)
        m2 = re.search(r"pid=(\d+)", line)
        if m2:
            return int(m2.group(1)), "?"
    return None


def proc_state(pid: int) -> tuple[str, str]:
    """返回 (STAT, 命令行)。查不到返回 ("", "")。

    ★ 为什么需要看 STAT（2026-10-24 实测踩到）：
      用户 `kill <pid>` 之后端口还是被占，一查才发现那个进程 STAT=**T**
      —— 它被 Ctrl+Z 暂停了。对 T 状态的进程，普通 SIGTERM 只会**挂起**
      （等它恢复运行才处理），所以端口一直不放，看起来像"kill 不掉"。
      ⇒ 这种情况必须先 `kill -CONT` 或直接 `kill -9`。
    """
    try:
        out = subprocess.run(["ps", "-o", "stat=,args=", "-p", str(pid)],
                             capture_output=True, text=True, timeout=3).stdout.strip()
    except Exception:  # noqa: BLE001
        return "", ""
    if not out:
        return "", ""
    parts = out.split(None, 1)
    return parts[0], (parts[1] if len(parts) > 1 else "")


def local_ip() -> str:
    try:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.connect(("8.8.8.8", 80))
        ip = s.getsockname()[0]
        s.close()
        return ip
    except Exception:  # noqa: BLE001
        return "127.0.0.1"


def _resolve_paths() -> tuple[str | None, str | None]:
    """返回 (front 路径, wrist 路径)。

    ★ 2026-10-18：换 USB 口后 `/dev/cam-front` 这类 **udev 符号链接会失效**
      （规则按 ID_PATH 绑定，物理口一变就不匹配了）。所以这里不能写死，
      找不到链接就退回 `record_h723.resolve_cameras()` 的自动识别
      （按 vendor id + 优先彩色节点，与录制侧同一套逻辑）。
    """
    root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    try:
        sys.path.insert(0, os.path.join(root, "tools"))
        from record_h723 import resolve_cameras  # noqa: PLC0415

        cams = resolve_cameras(640, 480, 30, verbose=False)
        return cams.get("realsense"), cams.get("usb")
    except Exception as e:  # noqa: BLE001
        print(f"  ⚠️ 自动识别相机失败（{e}），改用固定符号链接")
        return "/dev/cam-front", "/dev/cam-wrist"


def open_cameras(rot_front: int, rot_wrist: int) -> int:
    """打开两路相机并注册到看板。返回成功打开的路数。"""
    import cv2
    import numpy as np

    front_path, wrist_path = _resolve_paths()
    cases = [
        ("front", front_path, 640, 480, 30, None, rot_front),
        ("wrist", wrist_path, 1280, 1024, 60, "MJPG", rot_wrist),
    ]
    opened = 0
    for name, path, w, h, fps, fourcc, rot in cases:
        if not path:
            print(f"  ✗ {name}: 没识别到这类相机")
            continue
        real = os.path.realpath(path)
        if not os.path.exists(real):
            print(f"  ✗ {name}: {path} 不存在")
            continue
        cap = cv2.VideoCapture(real, cv2.CAP_V4L2)
        if not cap.isOpened():
            print(f"  ✗ {name}: 打不开（可能被别的进程占用 —— 录制进程正在跑？）")
            continue
        if fourcc:
            cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*fourcc))
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, w)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, h)
        cap.set(cv2.CAP_PROP_FPS, fps)
        for _ in range(5):
            cap.read()

        def _grab(c=cap, r=rot):
            ok, fr = c.read()
            if not ok or fr is None:
                return None
            if r == 180:
                return cv2.rotate(fr, cv2.ROTATE_180)
            if r == 90:
                return cv2.rotate(fr, cv2.ROTATE_90_CLOCKWISE)
            if r == 270:
                return cv2.rotate(fr, cv2.ROTATE_90_COUNTERCLOCKWISE)
            return np.ascontiguousarray(fr)

        status.set_preview(name, _grab)
        opened += 1
        print(f"  ✓ {name}: {w}x{h}@{fps} rotate={rot}")
    return opened


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", type=int, default=8090)
    ap.add_argument("--preview", action="store_true",
                    help="在本进程里打开两路相机做实时预览（**录制时不能用**，相机会被占用）")
    ap.add_argument("--rotate-front", type=int, default=0, choices=[0, 90, 180, 270])
    ap.add_argument("--rotate-wrist", type=int, default=180, choices=[0, 90, 180, 270],
                    help="腕部倒装 ⇒ 默认 180。必须与录制侧 --camera-wrist-rotate 同值。")
    args = ap.parse_args()

    if args.preview:
        print("正在打开相机……")
        n = open_cameras(args.rotate_front, args.rotate_wrist)
        if n == 0:
            print("⚠️ 一路都没打开；页面仍可用，但相机格会是空的")
        else:
            status.set_phase("idle", note="预览模式（相机由本进程占用，录制前请关掉）")
            # ★ 出图节奏对齐**录制视频的帧率**（25 Hz）：用户要的是"预览的时间感
            #   和录进视频的一致"，而不是 2 Hz 那种一顿一顿的。
            #   预览模式没有控制循环要保护，25 fps 的双路缩略图编解码这台机器扛得住。
            #   （录制中仍是 ~0.55 s/帧，见 `ArmH723Follower._register_camera_previews()`）
            #   0.04 s ⇒ 25 fps，正好对齐录制帧率。每路是**独立线程 + 自计时**，
            #   所以一路卡住不会拖死另一路（踩过：共用一个循环时 front 卡住 wrist 也停）。
            status.start_preview(interval_s=0.04, width=480, quality=65)
            # 占位标记：让 `record_h723.py` 在开录前就明确告知"相机被预览占着"，
            # 而不是等到解析相机时抛一个看不懂的错误。
            import atexit

            lock = "/tmp/h723_preview.pid"
            try:
                with open(lock, "w") as f:
                    f.write(str(os.getpid()))
                atexit.register(lambda: os.path.exists(lock) and os.remove(lock))
            except OSError:
                pass

    if not status.serve(args.port):
        h = port_holder(args.port)
        if h:
            pid = h[0]
            stat, cmd = proc_state(pid)
            print(f"❌ 端口 {args.port} 被占用：pid {pid}（{os.path.basename(h[1])}）")
            if cmd:
                print(f"   进程：{cmd[:110]}")
            if stat.startswith("T"):
                # 被暂停的进程：普通 kill 无效，必须先 CONT（见 proc_state 的注释）
                print("   ⚠️ 它现在是【已暂停】状态（STAT=T，多半是按了 Ctrl+Z）：")
                print("      普通 kill 只会挂起、不会生效，端口不会释放。")
                print(f"   处理：① 回原终端按 fg 让它继续；或")
                print(f"         ② kill -CONT {pid} && sleep 1 && kill {pid}")
                print(f"         ③ 强杀（会丢未保存的数据）：kill -9 {pid}")
                print(f"      或者换端口：--port {args.port + 1}")
            else:
                print(f"   处理：kill {pid}      或换端口：--port {args.port + 1}")
        else:
            print(f"❌ 端口 {args.port} 起不来（占用者查不到）")
            print(f"   处理：换端口：--port {args.port + 1}")
        return 2

    print(f"\n📊 看板： http://{local_ip()}:{args.port}/")
    if args.preview:
        print("   ⚠️ 相机被本进程独占 —— 调完位置请 Ctrl+C，再跑 record_h723.py")
    print("   Ctrl+C 退出")
    try:
        while True:
            time.sleep(1)
    except KeyboardInterrupt:
        pass
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
