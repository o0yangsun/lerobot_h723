#!/usr/bin/env python
"""探测摄像头 —— **走 LeRobot 的 OpenCVCamera 通道**（即我们实际要用的那条路）。

为什么不用裸 cv2：我们要验证的是"lerobot 能不能用这台相机"，
包括配置类字段、connect 预热、read_latest 语义。裸 cv2 测通了不代表接得上。

对每个候选索引：connect(warmup) → 连读 N 帧 → 报分辨率/实测帧率/亮度 → disconnect，
并把其中一帧存成图片（`--save-dir`），这样能**肉眼确认画面**而不只看数字。

判读：
  ✅ 有画面          亮度标准差正常
  ⚠️ 全黑或全白      能打开但没内容（曝光 / 格式 / 镜头盖）
  ❌ 打不开          权限 / 被占用 / 设备不存在

用法：
    python tools/probe_cameras.py                      # 扫索引 0..5
    python tools/probe_cameras.py --indices 0 2
    python tools/probe_cameras.py --index 0 --fps 30 --width 640 --height 480
"""

from __future__ import annotations

import argparse
import glob
import json
import os
import sys
import time

import numpy as np

try:
    from lerobot.cameras.opencv import OpenCVCamera, OpenCVCameraConfig
except ImportError as e:  # noqa: BLE001
    print(f"❌ 导不进 lerobot 的 OpenCVCamera：{e}")
    print("   请在装了 lerobot 的 venv 里跑（例如 ../.venv/bin/python）")
    raise SystemExit(2)


def list_nodes() -> None:
    print("【设备节点】")
    for pat, label in (
        ("/dev/video*", "内核节点"),
        ("/dev/v4l/by-id/*", "by-id（按型号/序列号，**同名摄像头会撞车**）"),
        ("/dev/v4l/by-path/*", "by-path（按 USB 物理口，**同名摄像头靠这个区分**）"),
    ):
        hits = sorted(glob.glob(pat))
        if not hits:
            print(f"  {label:<52} (无)")
            continue
        for h in hits:
            print(f"  {label:<52} {h} -> {os.path.realpath(h)}")

    print("\n【每个节点的身份】")
    import subprocess

    for d in sorted(glob.glob("/dev/video*")):
        try:
            out = subprocess.run(
                ["udevadm", "info", "-q", "property", "-n", d],
                capture_output=True, text=True, timeout=5,
            ).stdout
        except Exception:  # noqa: BLE001
            continue
        props = dict(
            line.split("=", 1) for line in out.splitlines() if "=" in line
        )
        print(
            "  %-14s vendor=%s model=%s serial=%s  product=%s"
            % (
                d,
                props.get("ID_VENDOR_ID", "?"),
                props.get("ID_MODEL_ID", "?"),
                props.get("ID_SERIAL_SHORT", "?"),
                props.get("ID_V4L_PRODUCT", "?"),
            )
        )


def probe_one(idx, fps: int, w: int, h: int, frames: int, save_dir: str | None) -> dict:
    res: dict = {"index": idx, "ok": False}
    cam = None
    try:
        cfg = OpenCVCameraConfig(index_or_path=idx, fps=fps, width=w, height=h)
        cam = OpenCVCamera(cfg)
        cam.connect(warmup=True)
        res["connected"] = True

        grabbed = []
        t0 = time.perf_counter()
        for _ in range(frames):
            grabbed.append(cam.read())
        dt = time.perf_counter() - t0

        arr = np.stack(grabbed)
        last = grabbed[-1]
        res.update(
            ok=True,
            shape=tuple(int(x) for x in last.shape),
            dtype=str(last.dtype),
            fps_measured=round(len(grabbed) / dt, 2) if dt > 0 else None,
            mean=round(float(arr.mean()), 2),
            std=round(float(arr.std()), 2),
            per_channel_mean=[round(float(last[..., c].mean()), 1) for c in range(last.shape[-1])],
        )
        if save_dir:
            os.makedirs(save_dir, exist_ok=True)
            try:
                import cv2

                p = os.path.join(save_dir, f"cam{idx}.png")
                # 通道顺序不定（RGB/BGR），只为肉眼确认画面，不做颜色校正
                cv2.imwrite(p, last[..., ::-1] if last.shape[-1] == 3 else last)
                res["saved"] = p
            except Exception as e:  # noqa: BLE001
                res["save_error"] = str(e)
    except Exception as e:  # noqa: BLE001
        res["error"] = f"{type(e).__name__}: {e}"
    finally:
        if cam is not None:
            try:
                cam.disconnect()
            except Exception:  # noqa: BLE001
                pass
    return res


def main() -> int:
    ap = argparse.ArgumentParser(description="探测摄像头（走 LeRobot OpenCVCamera）")
    ap.add_argument("--indices", type=int, nargs="*", default=None, help="要测的索引列表，默认 0..5")
    ap.add_argument("--fps", type=int, default=30)
    ap.add_argument("--width", type=int, default=640)
    ap.add_argument("--height", type=int, default=480)
    ap.add_argument("--frames", type=int, default=30, help="每个设备连读多少帧")
    ap.add_argument("--save-dir", default="/tmp", help="把最后一帧存这里（None 则不存）")
    ap.add_argument("--json", action="store_true", help="只输出 JSON")
    args = ap.parse_args()

    if not args.json:
        list_nodes()
        print()

    indices = args.indices if args.indices else list(range(6))
    results = []
    for i in indices:
        if not args.json:
            print(f"--- 索引 {i} (请求 {args.width}x{args.height} @ {args.fps}fps) ---")
        r = probe_one(i, args.fps, args.width, args.height, args.frames, args.save_dir)
        results.append(r)
        if args.json:
            continue
        if r["ok"]:
            verdict = "✅ 有画面"
            if r["std"] < 2.0:
                verdict = "⚠️ 能打开但画面几乎无变化（全黑/全白/镜头盖）"
            print(
                "  %s  实际 %s  %s  实测 %.1f fps  亮度 mean=%.1f std=%.1f  通道均值=%s"
                % (verdict, r["shape"], r["dtype"], r["fps_measured"] or 0.0,
                   r["mean"], r["std"], r["per_channel_mean"])
            )
            if r.get("saved"):
                print(f"  已存一帧：{r['saved']}")
        else:
            print(f"  ❌ 打不开：{r.get('error')}")

    if args.json:
        print(json.dumps(results, ensure_ascii=False, indent=2))

    good = [r["index"] for r in results if r["ok"] and r.get("std", 0) >= 2.0]
    print()
    print("=" * 70)
    if good:
        print(f"可用索引：{good}   ⇒ 用 --robot.camera_front_index={good[0]} 接入")
    else:
        print("没有可用摄像头。常见原因：不在 video 组 / 被别的进程占用 / 索引不对")
    print("=" * 70)
    return 0 if good else 1


if __name__ == "__main__":
    raise SystemExit(main())
