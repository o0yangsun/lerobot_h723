"""只读探针：确认 PC 端能从车端 `0x20` 上行里拿到【夹爪实测位置 / 力矩】。

━━━ 为什么需要它 ━━━
`gripper_obs_source=real`（数据集里记**夹爪实测位置 + 力矩**）是有前提的：
车端那一帧里必须真的带着这两个字段。这个脚本就是查这件事的三条判据：

  ① **数据段长度**：`59` = 新格式（含夹爪 pos 偏移 51 / tor 偏移 55）；
     `51` = 旧格式 ⇒ `gripper_pos_rad` / `gripper_tor_nm` 恒为 `None`，
     此时再怎么配 `gripper_obs_source=real` 都只会记到 `None`。
  ② **位置非 None 且会变**：夹爪动的时候它得跟着动，恒 0 说明字段没被填。
  ③ **力矩非 None**：夹紧/顶住时应显著非 0。

⚠️ 本脚本**只读**（一帧都不发），但**必须独占串口** ⇒ 跑之前先停掉遥操作/采集窗口。
   监控期间请不要同时开别的占串口的程序。

用法（小电脑上）：
    python examples/probe_gripper_obs.py --port /dev/ttyACM-follower --seconds 8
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

#: 新格式（带夹爪 pos/tor）与旧格式的数据段长度
DLEN_NEW = 59
DLEN_OLD = 51


def main() -> int:
    ap = argparse.ArgumentParser(description="从臂 0x20 夹爪观测字段只读探针")
    ap.add_argument("--port", default="/dev/ttyACM-follower")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--seconds", type=float, default=8.0, help="采样时长（秒），默认 8")
    ap.add_argument("--hz", type=float, default=2.0, help="打印频率（Hz），默认 2")
    args = ap.parse_args()

    print("打开 %s（只读，不发任何帧）..." % args.port)
    try:
        link = SerialLink(args.port, args.baud, name="follower")
    except Exception as e:  # noqa: BLE001
        print("❌ 打开串口失败：%s" % e)
        print("   （若遥操作/采集窗口还在跑，先停掉 —— 串口是独占的。）")
        return 2

    try:
        # ---- 等第一帧 ----
        deadline = time.perf_counter() + 3.0
        while time.perf_counter() < deadline and link.latest(ID_FOLLOWER_UP) is None:
            time.sleep(0.05)
        if link.latest(ID_FOLLOWER_UP) is None:
            print("❌ 3 秒内没有 0x20 上报帧 ⇒ 先确认车端在跑、SW3 在正确档位。")
            return 1
        print("链路通了。采样 %.0f 秒（%.0f Hz）...\n" % (args.seconds, args.hz))

        print("%-8s %-6s %-13s %-13s %-9s %s"
              % ("t(s)", "dlen", "夹爪位置(rad)", "夹爪力矩(N·m)", "命令回显", "六路位置(°) [前 3]"))
        print("-" * 96)

        period = 1.0 / args.hz
        t0 = time.perf_counter()
        last_seq = None
        seen_len: set[int] = set()
        pos_vals: list[float] = []
        tor_vals: list[float] = []
        n = 0

        while True:
            now = time.perf_counter()
            if now - t0 >= args.seconds:
                break
            got = link.latest(ID_FOLLOWER_UP)
            if got is not None and got[0] != last_seq:
                last_seq = got[0]
                data = got[1]
                up = decode_follower_uplink(data)
                n += 1
                seen_len.add(len(data))
                jd = [math.degrees(v) for v in up.joint_rad[:3]]
                if up.gripper_pos_rad is not None:
                    pos_vals.append(up.gripper_pos_rad)
                if up.gripper_tor_nm is not None:
                    tor_vals.append(up.gripper_tor_nm)
                print("%-8.2f %-6d %-13s %-13s %-9d %s"
                      % (now - t0, len(data),
                         ("%+.4f" % up.gripper_pos_rad) if up.gripper_pos_rad is not None else "None",
                         ("%+.4f" % up.gripper_tor_nm) if up.gripper_tor_nm is not None else "None",
                         up.gripper_state,
                         " ".join("%+6.2f" % v for v in jd)))
            time.sleep(period)

        # ---------------- 判据汇总 ----------------
        print()
        print("=" * 96)
        print("  判据汇总")
        print("=" * 96)
        print("  ① 数据段长度      : %s" % (sorted(seen_len) or "(没采到帧)"))
        if seen_len == {DLEN_NEW}:
            print("     ⇒ ✅ 新格式（%d）：夹爪 pos/tor 字段**在帧里**" % DLEN_NEW)
        elif DLEN_OLD in seen_len:
            print("     ⇒ ❌ 旧格式（%d）：**没有**夹爪 pos/tor ⇒ "
                  "`gripper_obs_source=real` 只会记到 None。" % DLEN_OLD)
            print("        车端要换带夹爪上行字段的那版固件。")
        else:
            print("     ⇒ ⚠️ 长度不在预期集合 {59, 51} 内，先确认车端固件版本。")

        print("  ② 夹爪位置        : %s"
              % ("✅ 采到 %d 个样本，范围 %+.4f ~ %+.4f rad（跨度 %.4f）"
                 % (len(pos_vals), min(pos_vals), max(pos_vals), max(pos_vals) - min(pos_vals))
                 if pos_vals else "❌ 全程为 None"))
        if pos_vals and (max(pos_vals) - min(pos_vals)) < 1e-6:
            print("     ⚠️ 跨度 ≈ 0 —— 采样期间夹爪没动（正常）；请**手动拨一下夹爪**再跑一次。")

        print("  ③ 夹爪力矩        : %s"
              % ("✅ 采到 %d 个样本，范围 %+.4f ~ %+.4f N·m"
                 % (len(tor_vals), min(tor_vals), max(tor_vals))
                 if tor_vals else "❌ 全程为 None"))
        if tor_vals and max(abs(v) for v in tor_vals) < 1e-6:
            print("     ⚠️ 全程 ≈ 0 —— 零状态下力矩本就是 0；**夹一下东西**再跑一次应显著非 0。")

        print()
        print("  ⇒ 结论：PC 端%s拿到夹爪实测信息。"
              % ("**能**" if (pos_vals and tor_vals) else "**拿不到**"))
        if pos_vals and tor_vals:
            print("     配合 `--robot.gripper_obs_source=real` 就能把这两个量记进数据集。")
        return 0
    finally:
        link.close()


if __name__ == "__main__":
    raise SystemExit(main())
