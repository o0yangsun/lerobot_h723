"""主臂板自检（只读，不驱动）—— 不依赖 lerobot 和 pyserial 之外的东西。

用途：接上主臂板后，确认 ① 串口能打开 ② 0x60 帧在按固件周期上报
      ③ 角度随手动而变 ④ 使能状态跟按键一致。

    python examples/probe_leader.py --port COM5
    python examples/probe_leader.py --port /dev/ttyACM0

退出：Ctrl+C
"""

from __future__ import annotations

import argparse
import math
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src"))

from lerobot_arm_h723.frame import (  # noqa: E402
    ID_LEADER_UP,
    SerialLink,
    decode_leader_uplink,
)


def main() -> int:
    ap = argparse.ArgumentParser(description="主臂板 0x60 上报自检")
    ap.add_argument("--port", required=True, help="主臂板串口，如 COM5 / /dev/ttyACM0")
    ap.add_argument("--baud", type=int, default=115200, help="USB CDC 虚拟串口，填什么都行")
    ap.add_argument("--channels", type=int, default=6, help="期望的关节路数（现状 6，扩夹爪后 7）")
    ap.add_argument("--rate", type=float, default=5.0, help="刷新显示频率(Hz)")
    args = ap.parse_args()

    print(f"打开 {args.port} ...")
    try:
        link = SerialLink(args.port, args.baud, name="leader-probe")
    except Exception as e:  # noqa: BLE001
        print(f"❌ 打开串口失败：{e}")
        print("   检查：串口号是否写对 / 板子是否插好 / 是否被别的程序占用（CLion 调试口也算）")
        return 2

    print("已打开。等待 0x60 帧（Ctrl+C 退出）...\n")
    last_print = 0.0
    try:
        while True:
            time.sleep(0.02)
            now = time.perf_counter()
            if now - last_print < 1.0 / args.rate:
                continue
            last_print = now

            got = link.latest(ID_LEADER_UP)
            if got is None:
                print(f"\r 没收到 0x60 帧 | 解析 ok={link.parser.ok} bad={link.parser.bad} …", end="")
                continue

            ts, data = got
            up = decode_leader_uplink(data)
            age_ms = (now - ts) * 1e3
            degs = [math.degrees(v) for v in up.joint_rad]

            bar = "  ".join(f"{d:+7.2f}" for d in degs)
            lock = "锁定(使能)" if up.locked else "自由(失能)"
            print(
                f"\r[{age_ms:5.1f}ms] {link.rx_hz(ID_LEADER_UP):5.1f}Hz  通路{len(degs)}  "
                f"{bar}  | {lock}  | ok={link.parser.ok} bad={link.parser.bad}   ",
                end="",
            )

            if len(degs) != args.channels:
                print(
                    f"\n  ⚠️ 帧里有 {len(degs)} 路，与期望的 {args.channels} 路不同 —— "
                    "若你刚扩了夹爪舵机，这是正常的（--channels 7）",
                    end="",
                )
    except KeyboardInterrupt:
        print("\n\n--- 汇总 ---")
        print(f"收到 0x60 帧      : {link.rx_frames}")
        print(f"实测上报率        : {link.rx_hz(ID_LEADER_UP):.1f} Hz（固件 usb_pc_report_ms=16 时约 55~62）")
        print(f"解析成功 / 失败帧 : {link.parser.ok} / {link.parser.bad}")
        print(f"发送帧数          : {link.tx_frames}（只读模式应为 0）")
        link.close()
        if link.rx_frames == 0:
            print("\n❌ 一帧都没收到。排查顺序：")
            print("   1) 换一个串口号试试（拔插后看端口是否变化）")
            print("   2) 板子上 AlgorithmTask 是否在调用 usb_pc_service()")
            print("   3) 用别的工具（串口助手）确认这个 COM 口有数据出来")
            return 1
        print("\n✅ 主臂板链路正常。")
        return 0


if __name__ == "__main__":
    raise SystemExit(main())
