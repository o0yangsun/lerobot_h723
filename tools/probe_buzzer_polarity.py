#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""判定板载蜂鸣器（主臂板 TIM12_CH2 / PB15）是**有源**还是**无源**。

原理
----
    有源（自带振荡器）  ⇒ **恒定高电平**就响（声音由内部振荡频率决定）
    无源（只有振膜）    ⇒ 必须给方波；给恒定高只会有"嗒"一声的瞬态

所以让固件交替播两种驱动各 3 次，同时用本机麦克风录音，然后看**哪一组有持续的单音**：

    · PWM 组有单音、DC 组只有瞬态  ⇒ 无源（结论：用 4 kHz PWM）
    · DC  组也有单音              ⇒ 有源（结论：用恒定高）

判定不依赖"人耳听"，也不依赖时序对齐 —— 先从能量包络里自动找出 6 个音块，
再按"前 3 个是 PWM、后 3 个是 DC"分类（顺序由本脚本控制）。

⚠️ 前提：**固件必须已经烧了 0x64 BEEP**（`User/Module/Buzzer/buzzer.c`）。
   没烧的话本脚本会一直读不到音块，并提示。

用法
----
    source tools/h723_env.sh
    python tools/probe_buzzer_polarity.py                 # 默认 /dev/ttyACM-leader
    python tools/probe_buzzer_polarity.py --port /dev/ttyACM-leader --device plughw:0,0
"""

from __future__ import annotations

import argparse
import math
import os
import subprocess
import sys
import time
import wave

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "src"))

from lerobot_arm_h723.frame import (  # noqa: E402
    BEEP_DRIVE_DC,
    BEEP_DRIVE_PWM,
    BEEP_TONE,
    ID_LEADER_BEEP,
    ID_LEADER_UP,
    SerialLink,
    build_frame,
    decode_leader_uplink,
    encode_leader_beep,
)

TONE_S = 1.0          # 固件 PAT_TONE 的时长
GAP_S = 0.7           # 每段之间的静音
REPS = 3              # 每种驱动各播几次
TARGET_HZ = 4000.0


def play_tone(link: SerialLink, drive: int) -> None:
    link.send(build_frame(ID_LEADER_BEEP, encode_leader_beep(BEEP_TONE, 0, drive)))


def load_wav(path: str) -> tuple[np.ndarray, int]:
    with wave.open(path, "rb") as w:
        n = w.getnframes()
        sr = w.getframerate()
        ch = w.getnchannels()
        raw = w.readframes(n)
    x = np.frombuffer(raw, dtype=np.int16).astype(np.float32) / 32768.0
    if ch > 1:
        x = x.reshape(-1, ch).mean(axis=1)
    return x, sr


def find_bursts(x: np.ndarray, sr: int, win_ms: float = 20.0) -> list[tuple[int, int]]:
    """按能量包络找"有声块"，返回 [(start_sample, end_sample), ...]。"""
    win = max(1, int(sr * win_ms / 1000.0))
    n = len(x) // win
    if n == 0:
        return []
    env = np.sqrt(np.mean(x[: n * win].reshape(n, win) ** 2, axis=1) + 1e-12)

    floor = float(np.percentile(env, 10))
    peak = float(np.percentile(env, 99))
    if peak <= floor * 1.5:
        return []
    thr = floor + 0.25 * (peak - floor)

    on = env > thr
    bursts: list[tuple[int, int]] = []
    i = 0
    min_len = int(0.25 * 1000.0 / win_ms)      # 至少 250 ms 才算一个音块
    while i < len(on):
        if on[i]:
            j = i
            while j < len(on) and on[j]:
                j += 1
            if (j - i) >= min_len:
                bursts.append((i * win, j * win))
            i = j
        else:
            i += 1
    return bursts


def tone_metrics(x: np.ndarray, sr: int, a: int, b: int) -> dict[str, float]:
    """一个音块内：4 kHz 峰相对"同频带邻域"的强度 + 峰值频率。"""
    seg = x[a:b]
    if len(seg) < int(sr * 0.1):
        return {"ratio": 0.0, "peak_hz": 0.0, "rms": 0.0}
    seg = seg * np.hanning(len(seg))
    spec = np.abs(np.fft.rfft(seg, n=1 << 15))
    freqs = np.fft.rfftfreq(1 << 15, 1.0 / sr)

    band = (freqs >= 500) & (freqs <= 10000)
    if not band.any():
        return {"ratio": 0.0, "peak_hz": 0.0, "rms": 0.0}

    # 峰值频率（500 Hz ~ 10 kHz 内）
    k = np.argmax(np.where(band, spec, 0.0))
    peak_hz = float(freqs[k])
    pk = float(spec[k])

    # 邻域底噪：4 kHz ±(400~1500 Hz) 的中位数
    nb = ((freqs > TARGET_HZ - 1500) & (freqs < TARGET_HZ - 400)) | (
        (freqs > TARGET_HZ + 400) & (freqs < TARGET_HZ + 1500)
    )
    noise = float(np.median(spec[nb])) if nb.any() else 1e-12
    ratio = pk / max(noise, 1e-9)
    rms = float(np.sqrt(np.mean(seg**2)))
    return {"ratio": ratio, "peak_hz": peak_hz, "rms": rms}


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default="/dev/ttyACM-leader")
    ap.add_argument("--device", default="plughw:0,0", help="arecord 设备")
    ap.add_argument("--wav", default="/tmp/buzzer_probe.wav")
    ap.add_argument("--gain", default=None, help="可选的 amixer 录音增益（0-100）")
    args = ap.parse_args()

    total = 0.6 + REPS * (TONE_S + GAP_S) * 2
    if args.gain is not None:
        subprocess.run(["amixer", "-q", "sset", "Capture", args.gain], check=False)

    link = SerialLink(args.port, 115200, name="buzzer-probe")
    try:
        t0 = time.perf_counter()
        first = None
        while time.perf_counter() - t0 < 3.0:
            got = link.latest(ID_LEADER_UP)
            if got is not None:
                first = got
                break
            time.sleep(0.05)
        if first is None:
            print(f"❌ {args.port} 上收不到 0x60 —— 主臂板没在跑？")
            return 2
        up = decode_leader_uplink(first[1])
        pose = [math.degrees(v) for v in up.joint_rad]
        print("主臂姿态: %s  locked=%s" % (" ".join("%+7.2f" % v for v in pose), up.locked))

        print(f"\n开始录音 {total:.1f}s，然后依次播 PWM×{REPS}、DC×{REPS} …")
        rec = subprocess.Popen(
            ["arecord", "-D", args.device, "-f", "S16_LE", "-r", "48000", "-c", "1",
             "-d", str(int(math.ceil(total))), args.wav],
            stdout=subprocess.DEVNULL, stderr=subprocess.PIPE,
        )
        time.sleep(0.6)

        for drive, label in ((BEEP_DRIVE_PWM, "PWM"), (BEEP_DRIVE_DC, "DC")):
            for i in range(REPS):
                play_tone(link, drive)
                print(f"  {label} #{i + 1}")
                time.sleep(TONE_S + GAP_S)

        rec.wait(timeout=total + 10)
    finally:
        try:
            link.close()
        except Exception:  # noqa: BLE001
            pass

    if not os.path.exists(args.wav):
        print("❌ 没有录到音频")
        return 3

    x, sr = load_wav(args.wav)
    print(f"\n录音：{len(x) / sr:.1f}s @ {sr} Hz")
    bursts = find_bursts(x, sr)
    print(f"检测到 {len(bursts)} 个音块（期望 {2 * REPS} 个）")
    if not bursts:
        print("❌ 一个音块都没找到 ⇒ 蜂鸣器没响。检查：① PB15 是否真的接蜂鸣器 ② 固件是否已烧")
        return 4

    met = [tone_metrics(x, sr, a, b) for a, b in bursts]
    for i, m in enumerate(met):
        print("  块%2d  峰值 %6.0f Hz  4k比 %6.1f  rms %.4f" % (i + 1, m["peak_hz"], m["ratio"], m["rms"]))

    half = max(1, len(met) // 2)
    pwm = met[:half]
    dc = met[half:]
    r_pwm = float(np.median([m["ratio"] for m in pwm]))
    r_dc = float(np.median([m["ratio"] for m in dc]))
    f_pwm = float(np.median([m["peak_hz"] for m in pwm]))
    f_dc = float(np.median([m["peak_hz"] for m in dc]))
    rms_dc = float(np.median([m["rms"] for m in dc]))

    print("\n" + "=" * 62)
    print("PWM 组：4k 比值 %6.1f，峰值 %6.0f Hz" % (r_pwm, f_pwm))
    print("DC  组：4k 比值 %6.1f，峰值 %6.0f Hz，rms %.4f" % (r_dc, f_dc, rms_dc))
    print("=" * 62)

    TONAL = 8.0       # 单音的"峰/邻域"比值经验门限
    pwm_tonal = r_pwm >= TONAL
    dc_tonal = r_dc >= TONAL

    if pwm_tonal and abs(f_pwm - TARGET_HZ) < 400:
        print("✅ PWM 组是 %.0f Hz 单音 ⇒ 无源蜂鸣器驱动正常" % f_pwm)
    elif pwm_tonal:
        print("⚠️ PWM 组有单音但频率是 %.0f Hz（期望 4000）⇒ 定时器 PSC/ARR 算错了" % f_pwm)

    if dc_tonal:
        print("👉 DC 组也有持续单音（%.0f Hz）⇒ 蜂鸣器**有源** ⇒ 用 BUZZER_DRIVE_DC" % f_dc)
        verdict = "ACTIVE"
    elif pwm_tonal:
        print("👉 DC 组没有单音 ⇒ 蜂鸣器**无源** ⇒ 用 BUZZER_DRIVE_PWM（当前默认）")
        verdict = "PASSIVE"
    else:
        print("❓ 两组都没有单音 —— 可能音量太小/麦克风没对着，先看上面的 rms 与峰值")
        verdict = "UNKNOWN"

    print(f"\n结论：{verdict}")
    return 0 if verdict != "UNKNOWN" else 5


if __name__ == "__main__":
    raise SystemExit(main())
