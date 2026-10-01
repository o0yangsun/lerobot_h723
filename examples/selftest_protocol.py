"""协议层自检 —— **不需要任何硬件**，也不依赖 lerobot。

用途：确认帧的组包 / 校验 / 状态机解析与固件实现一致，以及"长度驱动"的
      兼容性（6 路 vs 7 路）。改完 frame.py 后先跑这个，再去接板子。

    python examples/selftest_protocol.py
"""

from __future__ import annotations

import struct
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src"))

from lerobot_arm_h723.frame import (  # noqa: E402
    ANGLE_SCALE,
    FrameParser,
    build_frame,
    checksum,
    decode_follower_uplink,
    decode_leader_uplink,
    encode_follower_target,
    encode_leader_target,
)

FAILED: list[str] = []


def check(name: str, cond: bool, extra: str = "") -> None:
    mark = "PASS" if cond else "FAIL"
    print(f"[{mark}] {name}" + (f"  {extra}" if extra else ""))
    if not cond:
        FAILED.append(name)


def firmware_checksum(buf: bytes) -> tuple[int, int]:
    """逐字复刻固件的 usb_pc_put_check()：两个校验都取低 8 位。"""
    s = 0
    a = 0
    for b in buf:
        s = (s + b) & 0xFF
        a = (a + s) & 0xFF
    return s, a


def main() -> int:
    print("=" * 72)
    print("1) 校验算法 与 固件实现逐字节一致")
    print("=" * 72)
    for dlen in (1, 25, 27, 51):
        body = bytes([0xFF, 0x05, 0x60, dlen]) + bytes((i * 7 + 3) & 0xFF for i in range(dlen))
        check(f"dlen={dlen} 校验一致", checksum(body) == firmware_checksum(body))

    print()
    print("=" * 72)
    print("2) 组帧长度与车端/主臂固件的常量一致")
    print("=" * 72)
    f_leader_up = build_frame(0x60, bytes(25))
    check("0x60 帧长 = 4+25+2 = 31", len(f_leader_up) == 31, f"实际 {len(f_leader_up)}")
    f_leader_dn = build_frame(0x61, bytes(25))
    check("0x61 帧长 = 31", len(f_leader_dn) == 31)
    f_fol_up = build_frame(0x20, bytes(51))
    check("0x20 帧长 = 4+51+2 = 57（车端 ARM_JOINTS_BUF_LEN）", len(f_fol_up) == 57, f"实际 {len(f_fol_up)}")
    f_fol_dn = build_frame(0x21, bytes(27))
    check("0x21 帧长 = 4+27+2 = 33", len(f_fol_dn) == 33, f"实际 {len(f_fol_dn)}")

    print()
    print("=" * 72)
    print("3) 收帧状态机：分包 / 沾包 / 前导垃圾 / 校验坏帧")
    print("=" * 72)
    payload = bytes(range(25))
    frame = build_frame(0x60, payload)

    p = FrameParser()
    got = p.feed(frame[:5]) + p.feed(frame[5:19]) + p.feed(frame[19:])
    check("一帧分 3 次到达能还原", len(got) == 1 and got[0] == (0x60, payload))

    p = FrameParser()
    got = p.feed(b"\x11\x22\xff\x05\x99")  # 一个假的帧头 + 垃圾
    got += p.feed(frame)
    check("前导垃圾后仍能同步", len(got) == 1 and got[0] == (0x60, payload), f"got={len(got)}")

    p = FrameParser()
    bad = bytearray(frame)
    bad[-1] ^= 0xFF  # 破坏 addr_check
    got = p.feed(bytes(bad) + frame)
    check("坏帧被丢弃、后一帧仍能解出", len(got) == 1 and got[0] == (0x60, payload), f"got={len(got)}")
    check("坏帧计入 bad 计数", p.bad > 0, f"bad={p.bad}")

    p = FrameParser()
    two = build_frame(0x60, payload) + build_frame(0x20, bytes(51))
    got = p.feed(two)
    check("沾包：一包两帧都能解出", len(got) == 2 and got[0][0] == 0x60 and got[1][0] == 0x20)

    print()
    print("=" * 72)
    print("4) 长度驱动：6 路（现状）与 7 路（主臂加装夹爪后）都能解")
    print("=" * 72)
    rads6 = [0.1, -0.2, 0.3, 0.4, 0.5, 0.6]
    for n, rads in ((6, rads6), (7, rads6 + [0.7])):
        data = b"".join(struct.pack("<i", int(round(v * ANGLE_SCALE))) for v in rads) + bytes([1])
        up = decode_leader_uplink(data)
        ok = len(up.joint_rad) == n and up.locked == 1 and all(
            abs(got - want) < 1e-4 for got, want in zip(up.joint_rad, rads, strict=True)
        )
        check(f"0x60 / {n} 路 解码正确（dlen={len(data)}）", ok, f"→ {[round(x, 4) for x in up.joint_rad]}")

    print()
    print("=" * 72)
    print("5) 从臂 0x20 / 0x21 字段布局与固件下标对齐")
    print("=" * 72)
    pos = [0.1 * i for i in range(6)]
    vel = [-0.01 * i for i in range(6)]
    data = (
        b"".join(struct.pack("<i", int(round(v * ANGLE_SCALE))) for v in pos)
        + b"".join(struct.pack("<i", int(round(v * ANGLE_SCALE))) for v in vel)
        + bytes([1, 1, 0])  # gripper_state=CLOSE, 固定1, auto_ctrl_mode=0
    )
    check("0x20 数据段应为 51 字节", len(data) == 51, f"实际 {len(data)}")
    up = decode_follower_uplink(data)
    check(
        "0x20 位置/速度/夹爪 全部解对",
        len(up.joint_rad) == 6
        and up.gripper_state == 1
        and abs(up.joint_rad[5] - 0.5) < 1e-4
        and abs(up.joint_vel_rad_s[5] + 0.05) < 1e-4,
        f"pos={[round(x, 3) for x in up.joint_rad]} vel5={up.joint_vel_rad_s[5]:.4f} grip={up.gripper_state}",
    )

    dn = encode_follower_target(pos, gripper=1, control_state=1, process_state=0)
    check("0x21 数据段应为 27 字节（24+3）", len(dn) == 27, f"实际 {len(dn)}")
    # 复刻固件 uppack_pc_cmd_arm_data 的解析：Rx_data[4..27] 是关节，[28]夹爪 [29]ctrl [30]proc
    rx = bytes([0xFF, 0x05, 0x21, 27]) + dn
    check("固件按固定下标 4..27 读关节 → 第一个值对得上", abs(struct.unpack("<i", rx[4:8])[0] / 10000 - pos[0]) < 1e-6)
    check("固件下标 28 是夹爪", rx[28] == 1)
    check("固件下标 29 是 control_state", rx[29] == 1)
    check("固件下标 30 是 process_state", rx[30] == 0)

    ld = encode_leader_target(rads6, flag=1)
    check("0x61 数据段应为 25 字节（24+1）", len(ld) == 25, f"实际 {len(ld)}")
    check("0x61 最后一字节是生效标志", ld[-1] == 1)

    print()
    if FAILED:
        print(f"结果：{len(FAILED)} 项失败 → {FAILED}")
        return 1
    print("结果：全部通过 ✅  协议层可以放心接硬件了")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
