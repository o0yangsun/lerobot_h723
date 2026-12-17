#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""主臂夹爪标定（只读，不驱动任何电机）—— 为 "torque" 模式算出四个参数。

配合 `ArmH723LeaderConfig.gripper_control="torque"` 使用。

## 用法

    python examples/gripper_calib.py --port COM10

三个阶段（每阶段都有倒计时，跟着屏幕提示做）：

    ① 松手静止 3s   —— 手完全离开主臂夹爪，让它停在自然位置 ⇒ 得到【死区中心】
    ② 缓慢全行程 10s —— 把主臂夹爪从【全开】慢慢推到【全闭】（或反过来），再推回来
                        ⇒ 得到行程两端，从而算出【满量程跨度】
    ③ 松手静止 3s   —— 再确认一次中心

结束时会打印可以直接粘贴的 CLI 参数。

## 为什么不能省掉这一步

  * `gripper_center_rad` **必须**是"松手时的位置"。主臂第 7 路每次上电都做中位校准
    （`use_mid_cal[6]=1`）⇒ 上电瞬间读数恒为 0，但那只是**你上电时手的摆放位置**，
    不是固定的中位。每次上电姿态不同，0 点就不同。
  * 死区下限由读数噪声决定：实测"手接触但不转动"抖动 0.35~0.53°
    （≈0.006~0.009 rad），纯静置 0~1 刻度。所以死区至少要 3~5 倍噪声。
"""
from __future__ import annotations

import argparse
import math
import statistics
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
# 与运行位置无关地找到包：从本文件所在目录往上找 src/lerobot_arm_h723
for _base in (HERE, HERE.parent, *HERE.parents):
    if (_base / "src" / "lerobot_arm_h723").is_dir():
        sys.path.insert(0, str(_base / "src"))
        break
else:
    raise SystemExit("找不到 src/lerobot_arm_h723 —— 请从 lerobot_h723 仓库内运行本脚本")

from lerobot_arm_h723.frame import ID_LEADER_UP, SerialLink  # noqa: E402
from lerobot_arm_h723.joints import GRIPPER_NAME, pos_key  # noqa: E402

PHASES = [("松手静止", 3.0), ("缓慢全行程推拉", 10.0), ("松手静止", 3.0)]


def collect(link: SerialLink, seconds: float, label: str) -> list[float]:
    out: list[float] = []
    t0 = time.perf_counter()
    last = 0.0
    while (el := time.perf_counter() - t0) < seconds:
        time.sleep(0.01)
        got = link.latest(ID_LEADER_UP)
        if got is None:
            continue
        _, data = got
        # 数据段 = k×int32 弧度 + 1 字节使能 ⇒ 第 7 路是倒数第 9..6 字节
        k = (len(data) - 1) // 4
        if k < 7:
            print(f"\n  ❌ 0x60 只解出 {k} 路，主臂固件不是 7 路版本？")
            return out
        import struct

        (raw,) = struct.unpack_from("<i", data, 4 * 6)
        out.append(raw / 10000.0)
        if time.perf_counter() - last > 0.25:
            last = time.perf_counter()
            print(f"\r  [{label}] {el:4.1f}/{seconds:.0f}s   当前 {out[-1]:+.4f} rad "
                  f"({math.degrees(out[-1]):+7.2f}°)  样本 {len(out)}   ", end="")
    print()
    return out


def main() -> int:
    ap = argparse.ArgumentParser(description="主臂夹爪标定（只读）")
    ap.add_argument("--port", required=True, help="主臂板串口，如 COM10 / /dev/ttyACM0")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--deadband", type=float, default=0.05,
                    help="期望的死区半宽(rad)，默认 0.05 ≈ 2.9°")
    args = ap.parse_args()

    print(f"打开 {args.port} ...")
    try:
        link = SerialLink(args.port, args.baud, name="gripper-calib")
    except Exception as e:  # noqa: BLE001
        print(f"❌ 打开失败：{e}")
        return 2

    print("等待 0x60 帧 ...")
    for _ in range(200):
        if link.latest(ID_LEADER_UP) is not None:
            break
        time.sleep(0.05)
    else:
        print("❌ 5s 内没收到 0x60 帧。检查串口号 / 固件是否在跑 / 是否被别的程序占用。")
        link.close()
        return 1
    print("✅ 链路正常。\n")

    rest: list[float] = []
    sweep: list[float] = []
    try:
        for i, (label, secs) in enumerate(PHASES):
            print(f"--- 阶段 {i + 1}/3：{label}（{secs:.0f}s）---")
            if i == 1:
                print("    请把主臂夹爪从【全开】慢慢推到【全闭】，再推回【全开】。")
            got = collect(link, secs, label)
            (rest if i != 1 else sweep).extend(got)
    except KeyboardInterrupt:
        print("\n中断，用已采集的样本继续分析。")
    finally:
        link.close()

    if len(rest) < 10 or len(sweep) < 10:
        print(f"\n❌ 样本太少（静止 {len(rest)} / 行程 {len(sweep)}），无法标定。")
        return 1

    center = statistics.median(rest)
    rest_jitter = (max(rest) - min(rest)) if rest else 0.0
    lo, hi = min(sweep), max(sweep)
    span = hi - lo

    print("\n" + "=" * 78)
    print("标定结果")
    print("=" * 78)
    print(f"  松手位置（死区中心） : {center:+.4f} rad  ({math.degrees(center):+7.2f}°)")
    print(f"  松手时抖动           : {rest_jitter:.4f} rad  ({math.degrees(rest_jitter):.2f}°)"
          f"   ← 死区必须明显大于它")
    print(f"  全行程               : [{lo:+.4f}, {hi:+.4f}] rad"
          f"  = {span:.4f} rad ({math.degrees(span):.1f}°)")

    dz = max(args.deadband, rest_jitter * 5.0, 0.02)
    # 满量程 = 从中心推到行程端点的距离，再扣掉死区
    reach = max(abs(hi - center), abs(lo - center))
    fs = max(reach - dz, 0.05)

    ok = span > 0.05
    print()
    if not ok:
        print("  ⚠️ 全行程不足 0.05 rad（约 2.9°）—— 主臂夹爪几乎没动，标定不可靠。")
        print("     先确认：夹爪通道接了吗？推的时候读数有没有变？")
    print()
    print("  建议参数（直接粘到 lerobot-teleoperate / lerobot-record 后）:")
    print()
    print(f"    --teleop.gripper_control=torque \\")
    print(f"    --teleop.gripper_center_rad={center:.4f} \\")
    print(f"    --teleop.gripper_deadband_rad={dz:.4f} \\")
    print(f"    --teleop.gripper_full_scale_rad={fs:.4f}")
    print()
    print("  别忘了【两侧开关必须一致】:")
    print(f"    --robot.gripper_control=torque          （从臂侧，与 --teleop 取同一个值）")
    print("    烧录的车端固件也要是带 DMcontrol_motor_7(int8_t) 的那版。")
    print()
    print("  方向：默认 gripper_torque_sign=+1.0（往大角度推 ⇒ 车端 τ 正 = 张开方向）。")
    print("    ⚠️ 2026-10-13 实机翻转（原 −1.0 是 2026-10-08 标定时判反了）。")
    print("    实测若又出现【捏紧主臂夹爪、从臂反而张开】，把 --teleop.gripper_torque_sign 改成 -1.0。")
    print("=" * 78)
    return 0 if ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
