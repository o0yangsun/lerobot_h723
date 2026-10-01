#!/usr/bin/env python
"""USB 负载实验：两台相机满负荷跑时，串口通信质量会不会恶化。

要回答的问题（遥操作时"从臂停几秒又恢复"的头号嫌疑）：
    **两台相机 + 两条 STM32 CDC 串口挂在同一个 USB2.0 Hub 上**，
    相机的等时传输（YUYV 640x480@30 ≈ 18 MB/s/台）会不会把串口挤掉包？

做法：两段对照
    第 A 段：只读串口（相机不开）           → 基准
    第 B 段：只读串口 + 两台相机持续取帧    → 加载

**核心指标是「帧间最大间隔」**，因为"从臂停几秒"正是它的物理含义：
    空闲时 0x60 约每 18 ms 来一帧，最大间隔应该 ~20~30 ms；
    若加载后出现 **几百 ms 甚至几秒** 的间隔 ⇒ 串口被挤掉，实锤。

注意：全程**只读不发**，不会动机械臂。

用法：
    python tools/usb_load_test.py --cameras /dev/video6 /dev/video0 --seconds 12
    python tools/usb_load_test.py --seconds 12                     # 只做基准
    python tools/usb_load_test.py --cameras ... --fourcc MJPG       # 试 MJPG 是否改善
"""

from __future__ import annotations

import argparse
import threading
import time

import cv2

from lerobot_arm_h723.frame import (
    ID_FOLLOWER_UP,
    ID_LEADER_UP,
    SerialLink,
)


class CamSpinner:
    """持续读帧，模拟真实录制时的相机负载（帧直接丢掉，只为占带宽）。"""

    def __init__(self, src, w: int, h: int, fps: int, fourcc: str | None = None):
        self.src = src
        self.count = 0
        self.stop = False
        self.err = ""
        self.fourcc_used = ""
        self.shape = "-"
        self.cap = cv2.VideoCapture(src)
        if not self.cap.isOpened():
            self.err = f"打不开 {src}"
            return
        if fourcc:
            self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*fourcc))
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, w)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, h)
        self.cap.set(cv2.CAP_PROP_FPS, fps)
        cc = int(self.cap.get(cv2.CAP_PROP_FOURCC))
        self.fourcc_used = "".join(chr((cc >> (8 * i)) & 0xFF) for i in range(4))
        threading.Thread(target=self._loop, daemon=True).start()

    def _loop(self) -> None:
        while not self.stop:
            ok, f = self.cap.read()
            if ok:
                self.count += 1
                if self.shape == "-":
                    self.shape = f"{f.shape[1]}x{f.shape[0]}"

    def close(self) -> None:
        self.stop = True
        try:
            self.cap.release()
        except Exception:  # noqa: BLE001
            pass


def measure(link: SerialLink, nid: int, seconds: float) -> dict:
    """采样 seconds 秒，统计这条链路收到的帧数 / 解析失败 / **帧间最大间隔**。"""
    f0 = link.rx_frames
    b0 = link.parser.bad
    t0 = time.perf_counter()
    prev_ts: float | None = None
    prev_wall: float | None = None
    max_gap = 0.0
    gaps: list[float] = []

    while True:
        now = time.perf_counter()
        if now - t0 >= seconds:
            break
        got = link.latest(nid)
        if got is not None and got[0] != prev_ts:
            if prev_wall is not None:
                g = now - prev_wall
                gaps.append(g)
                if g > max_gap:
                    max_gap = g
            prev_ts, prev_wall = got[0], now
        time.sleep(0.002)

    dt = time.perf_counter() - t0
    frames = link.rx_frames - f0
    bad = link.parser.bad - b0
    gaps.sort()
    return {
        "hz": frames / dt if dt > 0 else 0.0,
        "frames": frames,
        "bad": bad,
        "max_gap_ms": max_gap * 1000,
        "p95_gap_ms": (gaps[int(len(gaps) * 0.95)] * 1000) if gaps else 0.0,
        "median_gap_ms": (gaps[len(gaps) // 2] * 1000) if gaps else 0.0,
    }


def main() -> int:
    ap = argparse.ArgumentParser(description="USB 负载实验（只读，不动机械臂）")
    ap.add_argument("--leader", default="/dev/ttyACM-leader")
    ap.add_argument("--follower", default="/dev/ttyACM-follower")
    ap.add_argument("--cameras", nargs="*", default=None)
    ap.add_argument("--seconds", type=float, default=12.0)
    ap.add_argument("--width", type=int, default=640)
    ap.add_argument("--height", type=int, default=480)
    ap.add_argument("--fps", type=int, default=30)
    ap.add_argument("--fourcc", default=None, help="给相机设的 FOURCC，例如 MJPG")
    args = ap.parse_args()

    print("=" * 84)
    print("  USB 负载实验：相机满负荷 vs 相机空闲，串口接收质量对照（全程只读）")
    print("=" * 84)

    leader = SerialLink(args.leader, name="leader")
    follower = SerialLink(args.follower, name="follower")
    time.sleep(1.5)

    def show(tag: str, name: str, r: dict) -> None:
        print(f"    {name}: {r['hz']:6.1f} Hz   解析失败 +{r['bad']:<4d}"
              f" 帧间隔 中位 {r['median_gap_ms']:6.1f} / P95 {r['p95_gap_ms']:7.1f}"
              f" / **最大 {r['max_gap_ms']:8.1f} ms**")

    print(f"\n[A] 基准：只读串口，相机不开 —— {args.seconds:g} s")
    a_l = measure(leader, ID_LEADER_UP, args.seconds)
    a_f = measure(follower, ID_FOLLOWER_UP, args.seconds)
    show("A", "主臂 0x60", a_l)
    show("A", "车端 0x20", a_f)

    if not args.cameras:
        print("\n（没给 --cameras。加上 `--cameras /dev/video6 /dev/video0` 再跑一次做对照）")
        leader.close()
        follower.close()
        return 0

    cams = [CamSpinner(c if not c.isdigit() else int(c), args.width, args.height,
                       args.fps, args.fourcc) for c in args.cameras]
    time.sleep(3.0)   # 等相机真正出流
    live = [c for c in cams if not c.err]
    print(f"\n    相机：{len(live)}/{len(cams)} 路就绪  "
          + "  ".join(f"{c.src}({c.shape},{c.fourcc_used})" for c in live))
    for c in cams:
        if c.err:
            print(f"    ⚠️ {c.err}")

    print(f"\n[B] 加载：相机持续取帧 —— {args.seconds:g} s")
    t0 = time.perf_counter()
    b_l = measure(leader, ID_LEADER_UP, args.seconds)
    b_f = measure(follower, ID_FOLLOWER_UP, args.seconds)
    dt = time.perf_counter() - t0
    show("B", "主臂 0x60", b_l)
    show("B", "车端 0x20", b_f)
    print(f"    相机合计吞吐：{sum(c.count for c in cams) / max(dt, 1e-6):.1f} 帧/s")

    print("\n" + "=" * 84)
    print("  对照结论")
    print("=" * 84)
    verdicts = []
    for name, a, b in (("主臂 0x60", a_l, b_l), ("车端 0x20", a_f, b_f)):
        drop = (a["hz"] - b["hz"]) / a["hz"] * 100 if a["hz"] else 0.0
        gap_ratio = b["max_gap_ms"] / a["max_gap_ms"] if a["max_gap_ms"] else 0.0
        if b["max_gap_ms"] > 300:
            v = f"❌ 出现 {b['max_gap_ms']:.0f} ms 断流（就是「从臂停住」的成因）"
        elif drop > 10 or b["bad"] > a["bad"] + 5:
            v = "⚠️ 有可测量的劣化"
        else:
            v = "✅ 基本无影响"
        print(f"  {name}: {a['hz']:6.1f} → {b['hz']:6.1f} Hz ({drop:+.1f}%)   "
              f"最大间隔 {a['max_gap_ms']:.0f} → {b['max_gap_ms']:.0f} ms "
              f"(×{gap_ratio:.1f})   {v}")
        verdicts.append(b["max_gap_ms"] > 300)

    print()
    if any(verdicts):
        print("  ⇒ **串口确实被相机挤掉了**。按优先级处理：")
        print("     ① 把相机换到**另一个物理 USB 口**（不同控制器，最有效）")
        print("     ② 给支持 MJPG 的相机设 fourcc=MJPG（D435 RGB 只支持 YUYV，对它无效）")
        print("     ③ 降分辨率/帧率")
    else:
        print("  ⇒ 这次没测出明显争抢。若「从臂停住」仍出现，改查主臂/车端固件与供电。")

    for c in cams:
        c.close()
    leader.close()
    follower.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
