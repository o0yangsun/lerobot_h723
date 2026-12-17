#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""主臂 —— 0x0302 无线链路监视器（只读，不写串口）

用途：把 HC-12 接收侧接 USB-TTL 到 PC，实时看主臂发出来的 7 路关节角。

帧格式（主臂 send_task.c / RobotArmController_t）：
    A5 | len_lo len_hi | seq | crc8 | cmd_lo cmd_hi | data[30] | crc16_lo crc16_hi
    总长 39B，len=30，cmd=0x0302
    data[0..27] = 7 × float32 小端，单位【度】（total_angle = counts × 360/4096）
    data[28..29] = 补零

★ CRC 表从固件源码 crc8_crc16.c 里解析，不硬编码、不猜。

用法：
    python wireless_0302_monitor.py --port COM11 --baud 115200 --secs 10
    python wireless_0302_monitor.py --port COM11 --plot        # 每 0.5s 打一行

输出：
    - 帧率 / 字节率 / CRC 通过率
    - 每路 min/max/span（判断"数据是否在动"）
    - 采样快照
"""
from __future__ import annotations

import argparse
import re
import struct
import sys
import time
from pathlib import Path

FRAME_LEN = 39
DATA_LEN = 30
CMD_ID = 0x0302
SOF = 0xA5

DEFAULT_CRC_SRC = (
    r"C:\Users\12054\Desktop\VLA-MIT\STM32H7232_UserController_1"
    r"\User\Algorithm\Crc8_Crc16\crc8_crc16.c"
)
JOINT_NAMES = ["J1", "J2", "J3", "J4", "J5", "J6", "J7(夹爪)"]


def load_crc_tables(path: str) -> tuple[list[int], list[int]]:
    """从固件源码解析 CRC8_table / wCRC_table（256 项）。读不到就 raise。"""
    src = Path(path).read_text(encoding="utf-8", errors="replace")

    def grab(name: str) -> list[int]:
        m = re.search(name + r"\s*\[\s*256\s*\]\s*=\s*\{(.*?)\};", src, re.S)
        if not m:
            raise RuntimeError(f"{path} 里找不到 {name}[256]")
        vals = [int(x, 16) for x in re.findall(r"0x([0-9a-fA-F]{1,4})", m.group(1))]
        if len(vals) != 256:
            raise RuntimeError(f"{name} 解析出 {len(vals)} 项，应为 256")
        return vals

    return grab("CRC8_table"), grab("wCRC_table")


def scan_frames(buf: bytes) -> tuple[list[bytes], int]:
    """返回 (合法候选帧列表, 丢弃字节数)。不做 CRC，只按帧头+长度对齐。"""
    out = []
    i = 0
    bad = 0
    n = len(buf)
    while i < n - FRAME_LEN:
        if (
            buf[i] == SOF
            and buf[i + 1] == (DATA_LEN & 0xFF)
            and buf[i + 2] == (DATA_LEN >> 8)
        ):
            out.append(buf[i : i + FRAME_LEN])
            i += FRAME_LEN
        else:
            bad += 1
            i += 1
    return out, bad


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default="COM11")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--secs", type=float, default=10.0)
    ap.add_argument("--crc-src", default=DEFAULT_CRC_SRC)
    ap.add_argument("--snap-every", type=float, default=0.5, help="快照间隔秒")
    args = ap.parse_args()

    try:
        import serial  # noqa: PLC0415
    except ImportError:
        print("缺 pyserial", file=sys.stderr)
        return 2

    t8, t16 = load_crc_tables(args.crc_src)

    def crc8(b: bytes) -> int:
        c = 0xFF
        for x in b:
            c = t8[c ^ x]
        return c

    def crc16(b: bytes) -> int:
        c = 0xFFFF
        for x in b:
            c = ((c >> 8) ^ t16[(c ^ x) & 0xFF]) & 0xFFFF
        return c

    ser = serial.Serial(args.port, args.baud, timeout=0.05)
    ser.reset_input_buffer()
    t0 = time.perf_counter()
    buf = bytearray()
    snap_t = t0
    rows: list[tuple[float, list[float]]] = []

    print(f"监听 {args.port} @ {args.baud}，{args.secs:.0f}s ...")
    print(f"{'时刻':>6s}  " + "  ".join(f"{n:>8s}" for n in JOINT_NAMES))
    while True:
        now = time.perf_counter()
        if now - t0 >= args.secs:
            break
        # ★ 不能 read(4096)：pyserial 会一直等到凑满 4096B 或超时，
        #   1299 B/s 下等于 3.1s 一次，快照粒度被拖成 3 秒。
        #   用 in_waiting 只取已到达的字节，才能真正做到 0.5s 粒度。
        n = ser.in_waiting
        chunk = ser.read(n if n else 1)
        if chunk:
            buf += chunk
        if now - snap_t >= args.snap_every:
            snap_t = now
            frames, _ = scan_frames(bytes(buf))
            good = [f for f in frames if crc8(f[:4]) == f[4] and crc16(f[:37]) == (f[37] | (f[38] << 8))]
            if good:
                v = list(struct.unpack("<7f", good[-1][7:35]))
                rows.append((now - t0, v))
                print(f"{now - t0:6.2f}  " + "  ".join(f"{x:+8.2f}" for x in v))
    dt = time.perf_counter() - t0
    ser.close()

    frames, bad = scan_frames(bytes(buf))
    ok8 = sum(1 for f in frames if crc8(f[:4]) == f[4])
    ok16 = sum(1 for f in frames if crc16(f[:37]) == (f[37] | (f[38] << 8)))
    print()
    print("=" * 78)
    print(f"时长 {dt:.2f}s   收到 {len(buf)}B ({len(buf) / dt:.0f} B/s)")
    print(f"候选帧 {len(frames)}   CRC8 通过 {ok8}   CRC16 通过 {ok16}   => {len(frames) / dt:.1f} fps")
    if not frames:
        print("⚠️ 一帧都没收到 —— 检查发送端/波特率/接线")
        return 1
    if ok16 < len(frames):
        print(f"⚠️ 有 {len(frames) - ok16} 帧 CRC 失败 ⇒ 无线误码，考虑降速或缩距离")
    print()
    print("各关节范围（deg）—— span≈0 说明这一路没动或读数冻结")
    for j, name in enumerate(JOINT_NAMES):
        col = [r[1][j] for r in rows] or [0.0]
        print(f"  {name:<8s} min {min(col):+8.2f}   max {max(col):+8.2f}   span {max(col) - min(col):7.2f}   末值 {col[-1]:+8.2f}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
