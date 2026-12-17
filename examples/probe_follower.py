"""车端（从臂）自检（只读，不驱动）—— 不依赖 lerobot。

用途：接上车端 USB 后，确认 ① 串口能打开 ② 0x20 帧在按固件周期上报（应约 52 Hz）
      ③ 6 关节位置/速度合理 ④ 夹爪状态。

    python examples/probe_follower.py --port COM7
    python examples/probe_follower.py --port /dev/ttyACM1

⚠️ 本脚本**只读**，一帧都不发 —— 所以不会驱动从臂，插着跑是安全的。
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
    ID_FOLLOWER_UP,
    SerialLink,
    decode_follower_uplink,
)

GRIPPER_TXT = {0: "OPEN", 1: "CLOSE"}


def main() -> int:
    ap = argparse.ArgumentParser(description="车端 0x20 上报自检")
    ap.add_argument("--port", required=True, help="车端串口，如 COM7 / /dev/ttyACM1")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--rate", type=float, default=5.0)
    args = ap.parse_args()

    print(f"打开 {args.port} ...")
    try:
        link = SerialLink(args.port, args.baud, name="follower-probe")
    except Exception as e:  # noqa: BLE001
        print(f"❌ 打开串口失败：{e}")
        return 2

    print("已打开。等待 0x20 帧（Ctrl+C 退出）...\n")
    last_print = 0.0
    try:
        while True:
            time.sleep(0.02)
            now = time.perf_counter()
            if now - last_print < 1.0 / args.rate:
                continue
            last_print = now

            got = link.latest(ID_FOLLOWER_UP)
            if got is None:
                print(f"\r 没收到 0x20 帧 | 解析 ok={link.parser.ok} bad={link.parser.bad} …", end="")
                continue

            ts, data = got
            up = decode_follower_uplink(data)
            age_ms = (now - ts) * 1e3
            degs = [math.degrees(v) for v in up.joint_rad]
            vel = [math.degrees(v) for v in up.joint_vel_rad_s]

            pos_s = " ".join(f"{d:+7.2f}" for d in degs)
            vel_s = " ".join(f"{v:+6.1f}" for v in vel)
            # 夹爪实测值（0x20 新格式 dlen=59 才有；旧固件为 None）
            if up.gripper_pos_rad is None:
                grip_meas = "grip=旧格式(无实测值)"
            else:
                grip_meas = (f"grip={math.degrees(up.gripper_pos_rad):+6.1f}° "
                             f"τ={up.gripper_tor_nm:+5.2f}N·m")
            print(
                f"\r[{age_ms:5.1f}ms] {link.rx_hz(ID_FOLLOWER_UP):5.1f}Hz "
                f"pos(°) {pos_s} | vel(°/s) {vel_s} | grip={GRIPPER_TXT.get(up.gripper_state, up.gripper_state)} "
                f"| {grip_meas} | dlen={len(data)} "
                f"| auto={up.auo_ctrl_mode} | ok={link.parser.ok} bad={link.parser.bad}   ",
                end="",
            )
    except KeyboardInterrupt:
        print("\n\n--- 汇总 ---")
        print(f"收到 0x20 帧      : {link.rx_frames}")
        print(f"实测上报率        : {link.rx_hz(ID_FOLLOWER_UP):.1f} Hz（固件 vTaskDelay(18) 时约 52）")
        print(f"解析成功 / 失败帧 : {link.parser.ok} / {link.parser.bad}")
        print(f"发送帧数          : {link.tx_frames}（只读模式应为 0）")
        link.close()
        if link.rx_frames == 0:
            print("\n❌ 一帧都没收到。排查顺序：")
            print("   1) 串口号是否写对；车端 USB 是否插在 PC 上（不是插在别的 HUB）")
            print("   2) 车端 TransmissionTask 是否在跑（ArmJointDataPack 在里面）")
            print("   3) 车端 MCU 是否正常上电运行")
            return 1
        print("\n✅ 从臂链路正常。")
        print("   接下来确认【两个拨杆】：sw3 = 上位机/PC 档，sw1 = 使能 —— 否则发指令从臂不会动。")
        return 0


if __name__ == "__main__":
    raise SystemExit(main())
