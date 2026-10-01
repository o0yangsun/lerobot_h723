#!/usr/bin/env python
"""网页版摄像头实时预览 —— 用浏览器看画面调焦，**不需要图形界面**。

比 GUI 版（preview_camera.py）好在：SSH 里、无 DISPLAY、VNC 里都能用；
还能同时看多台相机；带宽比 VNC 传桌面小得多，画面更流畅。

画面上叠的信息（对焦就看"清晰度"）：
    · 清晰度 = 拉普拉斯方差，**越大越锐利** ⇒ 慢慢转镜头让它尽量大
    · best  = 本次会话见过的最大值（转过去又转回来时用来比对）
    · fps / 分辨率 / 设备路径

用法（在 Ubuntu 上跑，然后浏览器打开提示的地址）：
    python tools/cam_web.py                          # 自动解析两台相机
    python tools/cam_web.py --sources 0 6            # 手动指定
    python tools/cam_web.py --sources /dev/video0 --port 8080

页面：
    /                两台相机并排
    /stream?c=0      单路 MJPEG 流（也可以直接嵌到自己页面里）
    /snap?c=0        下载当前帧 jpg
"""

from __future__ import annotations

import argparse
import datetime
import glob
import http.server
import os
import re
import socket
import subprocess
import threading
import time
import urllib.parse

import cv2
import numpy as np

VENDOR_NAMES = {"8086": "RealSense", "0bda": "USB Cam"}


# --------------------------------------------------------------------- 采集
class CamStream:
    def __init__(self, src, width: int, height: int, fps: int, label: str, quality: int = 80):
        self.src = src
        self.label = label
        self.fps_req = fps
        self.quality = quality
        self.lock = threading.Lock()
        self.jpeg: bytes | None = None
        self.stat = {"fps": 0.0, "focus": 0.0, "size": "-", "ok": False, "err": ""}
        self.best_focus = 0.0
        self.best_at = ""
        self._stop = False

        self.cap = cv2.VideoCapture(src)
        if not self.cap.isOpened():
            self.stat["err"] = f"打不开 {src}"
            return
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
        self.cap.set(cv2.CAP_PROP_FPS, fps)
        self.stat["ok"] = True
        threading.Thread(target=self._loop, daemon=True).start()

    def _loop(self) -> None:
        t0, n = time.perf_counter(), 0
        while not self._stop:
            ok, frame = self.cap.read()
            if not ok:
                time.sleep(0.05)
                continue
            gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
            focus = float(cv2.Laplacian(gray, cv2.CV_64F).var())
            n += 1
            dt = time.perf_counter() - t0
            fps_now = n / dt if dt > 0 else 0.0
            if dt >= 1.0:
                t0, n = time.perf_counter(), 0

            if focus > self.best_focus:
                self.best_focus = focus
                self.best_at = datetime.datetime.now().strftime("%H:%M:%S")

            h, w = frame.shape[:2]
            lines = [
                (f"{self.label}  {w}x{h}  fps {fps_now:4.1f}", (255, 255, 255)),
                (f"focus {focus:7.1f}  best {self.best_focus:7.1f} @{self.best_at}", (0, 255, 255)),
            ]
            for i, (txt, col) in enumerate(lines):
                y = 26 + 26 * i
                cv2.putText(frame, txt, (10, y), cv2.FONT_HERSHEY_SIMPLEX, 0.62, (0, 0, 0), 3, cv2.LINE_AA)
                cv2.putText(frame, txt, (10, y), cv2.FONT_HERSHEY_SIMPLEX, 0.62, col, 1, cv2.LINE_AA)

            ok2, buf = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, self.quality])
            if ok2:
                with self.lock:
                    self.jpeg = buf.tobytes()
                    self.stat = {"fps": fps_now, "focus": focus,
                                 "size": f"{w}x{h}", "ok": True, "err": ""}

    def frame(self) -> bytes | None:
        with self.lock:
            return self.jpeg

    def close(self) -> None:
        self._stop = True
        try:
            self.cap.release()
        except Exception:  # noqa: BLE001
            pass


# --------------------------------------------------------------------- 分辨率
def guess_label(src) -> str:
    node = f"/dev/video{src}" if isinstance(src, int) else str(src)
    try:
        out = subprocess.run(["udevadm", "info", "-q", "property", "-n", node],
                             capture_output=True, text=True, timeout=5).stdout
        props = dict(ln.split("=", 1) for ln in out.splitlines() if "=" in ln)
        vid = props.get("ID_VENDOR_ID", "")
        return f"{VENDOR_NAMES.get(vid, 'Cam')} {node}"
    except Exception:  # noqa: BLE001
        return node


def auto_sources(width: int, height: int) -> list[str]:
    """自动挑出能出画面的采集节点（排除 UVC 元数据节点）。"""
    picks: list[str] = []
    for node in sorted(glob.glob("/dev/video[0-9]*"),
                       key=lambda p: int(re.search(r"(\d+)$", p).group(1))):
        try:
            with open(f"/sys/class/video4linux/{os.path.basename(node)}/index") as f:
                if f.read().strip() != "0":
                    continue
        except OSError:
            continue
        cap = cv2.VideoCapture(node)
        if not cap.isOpened():
            cap.release()
            continue
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
        ok, _ = cap.read()
        cap.release()
        if ok:
            picks.append(node)
    return picks


# --------------------------------------------------------------------- HTTP
class Handler(http.server.BaseHTTPRequestHandler):
    streams: list[CamStream] = []
    page = ""

    def log_message(self, fmt, *a):  # 别刷屏
        pass

    def _send(self, code, ctype, body: bytes):
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):  # noqa: N802
        u = urllib.parse.urlparse(self.path)
        q = urllib.parse.parse_qs(u.query)
        if u.path == "/":
            self._send(200, "text/html; charset=utf-8", self.page.encode())
            return
        try:
            idx = int(q.get("c", ["0"])[0])
        except ValueError:
            idx = 0
        if idx < 0 or idx >= len(self.streams):
            self._send(404, "text/plain", b"no such camera")
            return
        cam = self.streams[idx]

        if u.path == "/snap":
            j = cam.frame()
            if j is None:
                self._send(503, "text/plain", b"no frame yet")
                return
            self._send(200, "image/jpeg", j)
            return

        if u.path == "/stream":
            self.send_response(200)
            self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
            self.end_headers()
            try:
                while True:
                    j = cam.frame()
                    if j is None:
                        time.sleep(0.05)
                        continue
                    self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\n")
                    self.wfile.write(f"Content-Length: {len(j)}\r\n\r\n".encode())
                    self.wfile.write(j + b"\r\n")
                    time.sleep(1.0 / max(cam.fps_req, 1))
            except (BrokenPipeError, ConnectionResetError):
                pass
            return

        self._send(404, "text/plain", b"not found")


def build_page(streams: list[CamStream], host: str) -> str:
    cards = []
    for i, c in enumerate(streams):
        warn = "" if c.stat["ok"] else f"<p style='color:#c00'>❌ {c.stat['err']}</p>"
        cards.append(f"""
      <div class="card">
        <h2>{c.label}</h2>
        {warn}
        <img src="/stream?c={i}" alt="{c.label}">
        <p><a href="/snap?c={i}" download="snap_{i}.jpg">下载当前帧</a></p>
      </div>""")
    return f"""<!DOCTYPE html>
<html lang="zh-CN"><head><meta charset="utf-8">
<title>摄像头预览</title>
<style>
  body {{ margin:0; padding:20px; background:#15161a; color:#e8e8ea;
         font:14px/1.6 system-ui,-apple-system,"Segoe UI","Noto Sans CJK SC",sans-serif; }}
  h1 {{ font-size:17px; font-weight:500; margin:0 0 4px; }}
  .sub {{ color:#9a9aa2; font-size:13px; margin-bottom:18px; }}
  .row {{ display:flex; flex-wrap:wrap; gap:16px; }}
  .card {{ background:#1e2026; border:1px solid #2e3138; border-radius:10px; padding:12px 14px; }}
  h2 {{ font-size:14px; font-weight:500; margin:0 0 8px; color:#c9c9d1; }}
  img {{ display:block; width:640px; max-width:100%; border-radius:6px; background:#000; }}
  a {{ color:#6ba7ff; text-decoration:none; font-size:13px; }}
  a:hover {{ text-decoration:underline; }}
  .tip {{ margin-top:20px; padding:10px 14px; background:#22242b; border-radius:8px;
          color:#b9b9c2; font-size:13px; }}
  code {{ font-family:ui-monospace,Consolas,monospace; color:#ffd479; }}
</style></head>
<body>
  <h1>摄像头实时预览</h1>
  <div class="sub">共 {len(streams)} 路 · 画面上的 <code>focus</code> 就是清晰度，<strong>越大越锐利</strong></div>
  <div class="row">{''.join(cards)}
  </div>
  <div class="tip">
    <strong>对焦方法</strong>：慢慢转镜头，让画面左上角 <code>focus</code> 这个数停在峰值附近
    （旁边的 <code>best</code> 会记住本次最大值，方便来回比对）。<br>
    画面卡顿时把分辨率降下来：<code>--width 640 --height 480</code>；或用 <code>/snap?c=0</code> 单张看。
  </div>
</body></html>"""


def main() -> int:
    ap = argparse.ArgumentParser(description="网页版摄像头预览")
    ap.add_argument("--sources", nargs="*", default=None,
                    help="设备路径或索引；不给就自动解析可用的采集节点")
    ap.add_argument("--port", type=int, default=8080)
    ap.add_argument("--host", default="0.0.0.0", help="默认 0.0.0.0（同一局域网内其他机器也能看）")
    ap.add_argument("--width", type=int, default=640)
    ap.add_argument("--height", type=int, default=480)
    ap.add_argument("--fps", type=int, default=30)
    ap.add_argument("--quality", type=int, default=80, help="JPEG 质量 1-100")
    args = ap.parse_args()

    if args.sources:
        srcs = [(int(s) if s.isdigit() else s) for s in args.sources]
    else:
        srcs = auto_sources(args.width, args.height)
        print(f"自动解析到 {len(srcs)} 路：{srcs}")
    if not srcs:
        print("❌ 没找到可用相机。试：python tools/cam_web.py --sources 0 6")
        return 1

    streams = [CamStream(s, args.width, args.height, args.fps, guess_label(s), args.quality)
               for s in srcs]
    time.sleep(2.0)   # 等首帧
    for c in streams:
        print(f"  {'✓' if c.stat['ok'] else '✗'} {c.label}  {c.stat.get('size', '-')}  "
              f"{c.stat.get('err', '')}")

    # 猜一个局域网 IP 方便用户直接复制
    ip = "127.0.0.1"
    try:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.connect(("8.8.8.8", 80))
        ip = s.getsockname()[0]
        s.close()
    except Exception:  # noqa: BLE001
        pass

    Handler.streams = streams
    Handler.page = build_page(streams, args.host)

    srv = http.server.ThreadingHTTPServer((args.host, args.port), Handler)
    print("\n" + "=" * 60)
    print(f"  打开浏览器访问：  http://{ip}:{args.port}/")
    print(f"  本机也可以：      http://localhost:{args.port}/")
    print("  Ctrl+C 退出")
    print("=" * 60 + "\n")
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        print("\n正在关闭……")
    finally:
        for c in streams:
            c.close()
        srv.server_close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
