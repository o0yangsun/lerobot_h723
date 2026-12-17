#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""盯着相机在 USB 总线上"在 / 不在"，用来抓**机械臂运动时被拉扯掉线**。

为什么需要它
------------
相机掉线的报错只有 `read failed (status=False)` / `errno=19 (No such device)`，
看不出是"软件崩了"还是"线被拽掉了"。本脚本每 0.2 s 查一次设备是否还在总线上，
一旦消失/回来就打一行带时间戳的记录 —— 你慢速走一遍机械臂全行程，
就能看出**掉线是不是发生在某个特定姿势**。

用法
----
    python tools/watch_cam_usb.py            # 默认盯 wrist（0bda:5883）
    python tools/watch_cam_usb.py --id 8086:0b07   # 盯 front（D435）

然后：**慢速把主臂/从臂走一遍全行程（尤其腕部大角度），同时看这个终端的输出**。
如果某段行程必然掉一次，就是线束被拉扯，不是软件问题。
"""

from __future__ import annotations

import argparse
import subprocess
import time


def present(vid_pid: str) -> bool:
    try:
        out = subprocess.run(["lsusb"], capture_output=True, text=True, timeout=3).stdout
    except Exception:  # noqa: BLE001
        return False
    return vid_pid.lower() in out.lower()


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--id", default="0bda:5883", help="vendor:product，默认 wrist 相机")
    ap.add_argument("--interval", type=float, default=0.2)
    args = ap.parse_args()

    was = present(args.id)
    drops = 0
    t0 = time.time()
    print(f"监视 {args.id} —— 当前 {'在线' if was else '不在'}。Ctrl+C 结束。")
    print("请慢速走一遍机械臂全行程，观察下面是否出现『掉线』。\n")
    try:
        while True:
            now = present(args.id)
            t = time.time() - t0
            if now != was:
                if now:
                    print(f"[{t:7.1f}s] ✅ 回来了")
                else:
                    drops += 1
                    print(f"[{t:7.1f}s] ❌ 掉线（第 {drops} 次）")
                was = now
            time.sleep(args.interval)
    except KeyboardInterrupt:
        pass
    print(f"\n共 {drops} 次掉线，观察 {time.time() - t0:.1f}s")
    if drops:
        print("⇒ 是**物理掉线**（USB 脱落/供电），不是软件问题：查线材长度、"
              "服务环余量、扎带是否绷紧、是否换了供电不足的 Hub。")
    else:
        print("⇒ 本次没抓到掉线；若录制时仍失败，请换更长的行程再试，或直接换线。")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
