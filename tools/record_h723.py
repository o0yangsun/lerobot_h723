#!/usr/bin/env python
"""一键录制启动器 —— 把调摄像头、防撞名、防抄错参数这三件事自动化。

背景（都是实际踩过的坑）：
  ① `by-path` / 索引会随**插拔和 USB 口**变化，手抄到命令里迟早抄错或失效
     （实测 D435 插上后连续枚举 3 次、中间断开 2 次）
  ② `repo_id` 撞名会直接 `FileExistsError` 崩掉（lerobot 用 mkdir(exist_ok=False)）
  ③ `--robot.max_relative_target` 漏写会变成"完全不限速"，很难发现

它做的事：
  1. 扫描 /dev/video0..N，用 udevadm 取 vendor，只保留**采集节点**（sysfs index=0）
  2. 逐个**试打开**，只挑真能出画面的；顺带判彩色/单色
  3. 按 vendor 归类（8086=RealSense / 其他=普通 USB 摄像头），打印映射表
  4. 自动给 repo_id 加时间戳（永不撞名），拼出完整命令并执行

用法：
    python tools/record_h723.py --dry-run                 # 只看它解析出什么，不录
    python tools/record_h723.py --episodes 3 --episode-time 20
    python tools/record_h723.py --no-camera               # 不接相机
    python tools/record_h723.py --front yutek --wrist realsense   # 对调前后视角
"""

from __future__ import annotations

import argparse
import datetime
import glob
import os
import re
import subprocess
import sys
from pathlib import Path

VENDOR_NAMES = {"8086": "realsense", "0bda": "usb"}


def node_index(node: str) -> str | None:
    """读 sysfs 的 index 属性：0 = 采集节点，1 = UVC 元数据节点（打不开，要排除）。"""
    name = os.path.basename(node)
    try:
        with open(f"/sys/class/video4linux/{name}/index") as f:
            return f.read().strip()
    except OSError:
        return None


def node_props(node: str) -> dict[str, str]:
    try:
        out = subprocess.run(
            ["udevadm", "info", "-q", "property", "-n", node],
            capture_output=True, text=True, timeout=5,
        ).stdout
    except Exception:  # noqa: BLE001
        return {}
    return {k: v for k, v in (ln.split("=", 1) for ln in out.splitlines() if "=" in ln)}


def try_open(node: str, w: int, h: int, fps: int) -> tuple[bool, str, bool]:
    """返回 (能否出画面, 说明, 是否彩色)。"""
    import cv2
    import numpy as np

    cap = cv2.VideoCapture(node)
    if not cap.isOpened():
        cap.release()
        return False, "打不开", False
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, w)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, h)
    cap.set(cv2.CAP_PROP_FPS, fps)
    ok, frame = cap.read()
    cap.release()
    if not ok or frame is None:
        return False, "打开了但读不到帧", False
    means = [float(frame[..., c].mean()) for c in range(frame.shape[-1])]
    color = (max(means) - min(means)) > 3.0
    hh, ww = frame.shape[:2]
    return True, f"{ww}x{hh} {'彩色' if color else '单色'}", color


def resolve_cameras(width: int, height: int, fps: int, verbose: bool = True):
    """返回 {类别: 设备路径}，只含能真正打开画面的。"""
    found: dict[str, str] = {}
    if verbose:
        print("【摄像头解析】")
    for node in sorted(glob.glob("/dev/video[0-9]*"),
                       key=lambda p: int(re.search(r"(\d+)$", p).group(1))):
        idx = node_index(node)
        props = node_props(node)
        vid = props.get("ID_VENDOR_ID", "?")
        kind = VENDOR_NAMES.get(vid, "usb")
        tag = f"{node}  vendor={vid} idx={idx} -> {kind}"
        if idx not in (None, "0"):
            if verbose:
                print(f"  · {tag}  (元数据节点，跳过)")
            continue
        ok, note, _ = try_open(node, width, height, fps)
        if not ok:
            if verbose:
                print(f"  ✗ {tag}  {note}")
            continue
        if verbose:
            print(f"  ✓ {tag}  {note}")
        found.setdefault(kind, node)
    return found


def main() -> int:
    ap = argparse.ArgumentParser(description="一键录制启动器")
    ap.add_argument("--episodes", type=int, default=3)
    ap.add_argument("--episode-time", type=float, default=20)
    ap.add_argument("--reset-time", type=float, default=10)
    ap.add_argument("--fps", type=int, default=30)
    ap.add_argument("--task", default="pick up the block")
    ap.add_argument("--repo-id", default="h723_demo")
    ap.add_argument("--max-rel", type=float, default=0.25)
    ap.add_argument("--width", type=int, default=640)
    ap.add_argument("--height", type=int, default=480)
    ap.add_argument("--leader", default="/dev/ttyACM-leader")
    ap.add_argument("--follower", default="/dev/ttyACM-follower")
    ap.add_argument("--front", default="realsense", choices=["realsense", "usb", "none"],
                    help="哪个通道当 front（默认 realsense=清晰的那台做第三人称）")
    ap.add_argument("--wrist", default="usb", choices=["realsense", "usb", "none"])
    ap.add_argument("--no-camera", action="store_true")
    ap.add_argument("--home", default="/home/nhs/Desktop/h723_lerobot/datasets")
    ap.add_argument("--dry-run", action="store_true", help="只打印解析结果和命令，不执行")
    args = ap.parse_args()

    root = os.path.expanduser("~/Desktop/h723_lerobot")
    cams = {} if args.no_camera else resolve_cameras(args.width, args.height, args.fps)
    if not args.no_camera:
        print()

    # repo_id 加时间戳：lerobot 用 mkdir(exist_ok=False)，同名必崩
    repo = f"{args.repo_id}_{datetime.datetime.now().strftime('%Y%m%d_%H%M%S')}"

    cmd = [
        f"{root}/.venv/bin/lerobot-record",
        "--robot.type=arm_h723_follower", f"--robot.port={args.follower}",
        "--robot.discover_packages_path=lerobot_arm_h723",
        f"--robot.max_relative_target={args.max_rel}",
    ]
    for slot, want in (("front", args.front), ("wrist", args.wrist)):
        if want == "none":
            continue
        if want not in cams:
            print(f"❌ 你要求 {slot}={want}，但没解析到可用的这类摄像头。")
            print(f"   当前可用：{cams or '（无）'}")
            return 2
        cmd.append(f"--robot.camera_{slot}_path={cams[want]}")

    cmd += [
        "--teleop.type=arm_h723_leader", f"--teleop.port={args.leader}",
        f"--dataset.repo_id={repo}", f"--dataset.single_task={args.task}",
        f"--dataset.num_episodes={args.episodes}",
        f"--dataset.episode_time_s={args.episode_time:g}",
        f"--dataset.reset_time_s={args.reset_time:g}",
        f"--dataset.fps={args.fps}",
        "--dataset.push_to_hub=false", "--play_sounds=false",
        # ★ 时间戳由本脚本加（这样能在开录前就把最终路径打印给你）。
        #   必须同时告诉 lerobot 别再追一次，否则会出现
        #   `h723_demo_20260930_201612_20260930_201614` 这种双时间戳（实测踩过）。
        "--dataset.no_stamp=true",
    ]

    ds_dir = os.path.join(args.home, repo)
    print("【将执行的命令】")
    print(f"  HF_LEROBOT_HOME={args.home} \\")
    for i, c in enumerate(cmd):
        end = "" if i == len(cmd) - 1 else " \\"
        print(("  " if i == 0 else "      ") + c + end)
    print()
    print(f"  数据会落在：{ds_dir}")

    # ★ 记住这次的数据集路径，让后面的自检/replay 不用手抄路径。
    #   起因：`repo_id` 永远带时间戳，手写 `$HF_LEROBOT_HOME/<名字>` 必然找不到目录。
    #   ⚠️ 路径必须与 check_dataset.py / analyze_episode.py 完全一致：
    #      它们用 `Path(__file__).parent.parent`（= lerobot_h723/），这里也必须，
    #      不能去用 --home 的父目录（踩过：指针写到了 h723_lerobot/.calib）。
    pointer = Path(__file__).resolve().parent.parent / ".calib" / "last_dataset.txt"
    try:
        pointer.parent.mkdir(parents=True, exist_ok=True)
        pointer.write_text(ds_dir)
    except OSError as e:
        print(f"  ⚠️ 写不了 last_dataset 指针（{e}），后面的自检要手动给路径")

    repo_only = os.path.basename(ds_dir)
    print()
    print("=" * 72)
    print("  录完之后，直接复制下面这几条（不用手抄路径）：")
    print("=" * 72)
    print("  h723-check                       # 结构/数值自检（自动用上次数据集）")
    print("  h723-analyze                     # 跟丢/冻结分析（自动用上次数据集）")
    print("  h723-replay 0                    # 回放 episode 0（会真的驱动从臂）")
    print()
    print("  想手写的话，等价命令是：")
    print(f"    lerobot-replay --robot.type=arm_h723_follower \\")
    print(f"        --robot.port={args.follower} \\")
    print(f"        --robot.discover_packages_path=lerobot_arm_h723 \\")
    print(f"        --dataset.repo_id={repo_only} --dataset.episode=0")

    if args.dry_run:
        print("\n(--dry-run：没有真的开录)")
        return 0

    env = dict(os.environ, HF_LEROBOT_HOME=args.home)
    print("\n开始录制……（主臂先按一次 PA15 才能拖动）\n")
    return subprocess.call(cmd, env=env)


if __name__ == "__main__":
    raise SystemExit(main())
