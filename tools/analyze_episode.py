#!/usr/bin/env python
"""分析录制数据里的「从臂跟丢」窗口 —— 判定问题在链路还是从臂。

为什么要专门分析这个：遥操作时"从臂停住几秒又恢复"有两个完全不同的成因，
修法也完全不同，而肉眼看日志分不出来：

  A. **链路侧**：主臂的 0x60 没按时到 ⇒ 我们的代码"保持上一次值"
     ⇒ 下发的目标不变 ⇒ 从臂原地不动
     **特征：停住期间 action 也一动不动（Δaction ≈ 0）**
  B. **从臂侧**：目标一直在变，但从臂没执行
     （车端固件堵转保护误判卸载推力 / 伺服没响应 / 被软限位钳住）
     **特征：停住期间 action 在变，但 observation.state 不变**

判据就一句：**看停住那几帧里 action 到底动没动。**

用法：
    python tools/analyze_episode.py <数据集目录>
    python tools/analyze_episode.py <数据集目录> --thr-deg 2 --min-frames 5
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import numpy as np
import pandas as pd

# 6 个臂关节的显示标签。夹爪等额外列不走这里 —— 见 label_of()
JOINTS = [f"J{i}" for i in range(1, 7)]

#: 夹爪列名前缀。`action[gripper.*]` 与 `observation.state[gripper.*]` **量纲不同**
#: （前者是归一化指令，后者是电机实测角度）⇒ 不参与跟丢判定，见 main() 里的 cmp_idx。
GRIPPER_COL = "gripper"


def label_of(i: int, name: str) -> str:
    """显示标签：前 6 路叫 J1..J6，其余用列名前缀（如 `gripper`）。"""
    return f"J{i + 1}" if i < 6 else name.split(".")[0]


def feature_names(root: Path, key: str) -> list[str] | None:
    """从 `meta/info.json` 取该列的 `names`（lerobot 会把关节名列进去）。"""
    try:
        info = json.loads((root / "meta" / "info.json").read_text())
        names = info["features"][key].get("names")
        return list(names) if names else None
    except Exception:  # noqa: BLE001
        return None


def load(root: Path):
    """读 `(act, obs, ep, ts, names)`。

    ★★ 2026-10-13 修：`act` 与 `obs` 必须**按列名对齐**，不能直接相减。
    起因：`observation.state` 现在有 8 列（6 关节 + 夹爪位置 + **夹爪力矩**），
    而 `action` 只有 7 列 ⇒ `act - obs` 直接 `ValueError`（本工具就是这么崩的）。
    也**不能"按位置切前 7 列"** —— 两侧列序一旦不同就会**静默算错关节**，
    这正是本工程最怕的那类故障。⇒ 用 `meta/info.json` 的 `names` 对齐，
    只保留两边同名的列，并把缺席的列显式报出来。
    """
    files = sorted(root.glob("data/**/*.parquet"))
    if not files:
        print(f"❌ {root} 下没有 data/**/*.parquet")
        raise SystemExit(2)
    df = pd.concat([pd.read_parquet(f) for f in files], ignore_index=True)
    act = np.stack([np.asarray(x, dtype=float) for x in df["action"]])
    obs = np.stack([np.asarray(x, dtype=float) for x in df["observation.state"]])
    ep = df["episode_index"].to_numpy()
    ts = df["timestamp"].to_numpy(dtype=float)

    an = feature_names(root, "action")
    on = feature_names(root, "observation.state")
    if an and on:
        if an == on:
            return act, obs, ep, ts, an
        common = [n for n in an if n in on]
        drop = [n for n in an if n not in on]
        if drop:
            print(f"  ⚠️ action 里这些列在 observation.state 中缺席，不参与跟差统计：{drop}")
        if not common:
            print("  ❌ action 与 observation.state 没有任何同名列 ⇒ 无法对齐，先查数据集")
            raise SystemExit(2)
        return (act[:, [an.index(n) for n in common]],
                obs[:, [on.index(n) for n in common]], ep, ts, common)

    n = min(act.shape[1], obs.shape[1])
    print(f"  ⚠️ 读不到 info.json 的 names ⇒ 退回按位置取前 {n} 列（有列序风险，请核对）")
    return act[:, :n], obs[:, :n], ep, ts, [f"col{i}" for i in range(n)]



def runs_of(mask: np.ndarray, min_len: int) -> list[tuple[int, int]]:
    """找出 mask 里连续的 True 段（长度 >= min_len），返回 [(start, end_inclusive), ...]"""
    out: list[tuple[int, int]] = []
    i = 0
    n = len(mask)
    while i < n:
        if not mask[i]:
            i += 1
            continue
        j = i
        while j + 1 < n and mask[j + 1]:
            j += 1
        if j - i + 1 >= min_len:
            out.append((i, j))
        i = j + 1
    return out


def last_dataset() -> Path | None:
    """读 record_h723.py 留下的"上次录制的数据集"指针（理由同 check_dataset.py）。"""
    p = Path(__file__).resolve().parent.parent / ".calib" / "last_dataset.txt"
    try:
        d = Path(p.read_text().strip())
    except OSError:
        return None
    return d if d.is_dir() else None


def main() -> int:
    ap = argparse.ArgumentParser(description="分析从臂跟丢窗口")
    ap.add_argument("root", nargs="?", default=None,
                    help="数据集目录；不给就用上次录制的那条（record_h723.py 记的指针）")
    ap.add_argument("--thr-deg", type=float, default=2.0,
                    help="判定跟丢的误差阈值（度），默认 2")
    ap.add_argument("--min-frames", type=int, default=5,
                    help="连续多少帧超阈值才算一次跟丢，默认 5")
    ap.add_argument("--fps", type=float, default=30.0)
    args = ap.parse_args()

    if args.root is None:
        d = last_dataset()
        if d is None:
            print("❌ 没给目录，也没有上次录制的记录。请显式给一个数据集目录。")
            return 2
        print(f"（未给目录，自动使用上次录制的数据集：{d}）")
        root = d
    else:
        root = Path(args.root).expanduser().resolve()
    act, obs, ep, ts, names = load(root)
    labels = [label_of(i, n) for i, n in enumerate(names)]
    err = act - obs
    thr = np.deg2rad(args.thr_deg)

    # ★★ 口径过滤（2026-10-13）：夹爪那一列**不能**参与"跟丢"判定。
    #   源码证据（`arm_h723_leader.get_action()`，:443-447）：
    #     `gripper_control == "torque"` 时 action[gripper.pos] = `_gripper_to_torque(raw)`
    #       ⇒ **归一化力矩指令 −1.0..+1.0**
    #   而 observation.state[gripper.pos] = 从臂夹爪电机的**实测角度(rad)**
    #       （`_last_obs_gripper_rad`，量程约 −2.39..+0.30）
    #   ⇒ 两者连量纲都不同，相减得到的那 ~29° 是**口径差**，跟"从臂跟丢了"毫无关系。
    #   不过滤的后果实测过：它会污染【①】整行，并把【②】的窗口判定带偏
    #   （5 个窗口里 3 个是它引起的，其中 1 个"持续 30.0s"）。
    cmp_idx = [j for j, n in enumerate(names) if not n.startswith(GRIPPER_COL)]
    skipped = [labels[j] for j in range(len(labels)) if j not in cmp_idx]
    if skipped:
        print(f"  ⚠️ 口径不同、**不参与**跟丢判定：{', '.join(skipped)}"
              f"（action 是归一化力矩指令 −1..+1，observation.state 是夹爪电机实测角度 rad）")
    if not cmp_idx:
        print("  ❌ 没有任何可比列 ⇒ 无法分析")
        return 2

    print("=" * 92)
    print(f"  跟丢分析：{root.name}   {len(act)} 帧 / {len(set(ep.tolist()))} episode"
          f"   阈值 {args.thr_deg}°  连续 {args.min_frames} 帧")
    print("=" * 92)

    # ---------- 1. 每路整体统计 ----------
    print("\n【① 每路跟随误差 |action − observation.state|（度）】")
    print(f"  {'关节':<6}{'均值':>9}{'中位':>9}{'95%':>9}{'最大':>9}   判读")
    print("  " + "-" * 62)
    worst_joint, worst_mean, worst_idx = None, -1.0, cmp_idx[0]
    for j, name in enumerate(labels):
        a = np.abs(err[:, j]) * 180 / np.pi
        if j not in cmp_idx:
            print(f"  {name:<6}{a.mean():>9.2f}{np.median(a):>9.2f}"
                  f"{np.percentile(a, 95):>9.2f}{a.max():>9.2f}   ⚪ 口径不同（不判定）")
            continue
        note = "✅ 正常" if a.mean() < 1.0 else ("⚠️ 偏大" if a.mean() < 3 else "❌ 明显跟丢")
        print(f"  {name:<6}{a.mean():>9.2f}{np.median(a):>9.2f}"
              f"{np.percentile(a, 95):>9.2f}{a.max():>9.2f}   {note}")
        if a.mean() > worst_mean:
            worst_mean, worst_joint, worst_idx = a.mean(), name, j

    # ---------- 2. 找"跟丢窗口" ----------
    print("\n【② 跟丢窗口（任一路超阈值即计入）】")
    flags = np.zeros_like(err, dtype=bool)
    flags[:, cmp_idx] = np.abs(err[:, cmp_idx]) > thr
    mask = flags.any(axis=1)
    # 按 episode 分段找，避免跨 episode 拼接
    windows: list[tuple[int, int]] = []
    for e in sorted(set(ep.tolist())):
        idx = np.where(ep == e)[0]
        if len(idx) == 0:
            continue
        sub = mask[idx]
        for s, t in runs_of(sub, args.min_frames):
            windows.append((int(idx[s]), int(idx[t])))

    if not windows:
        print(f"  ✅ 没有超过 {args.thr_deg}° 且持续 {args.min_frames} 帧的跟丢窗口")
    else:
        print(f"  共 {len(windows)} 个窗口\n")
        print(f"  {'#':<4}{'时刻':>9}{'时长':>8}{'涉及关节':<18}"
              f"{'主臂动了?':>12}{'从臂动了?':>12}   判读")
        print("  " + "-" * 88)
        for k, (s, t) in enumerate(windows, 1):
            dur = (t - s + 1) / args.fps
            jj = [labels[j] for j in range(len(labels)) if flags[s:t + 1, j].any()]
            # 窗口内主臂/从臂各自的最大位移（只统计涉及到的关节）
            ja = [j for j in range(len(labels)) if labels[j] in jj]
            d_act = float(np.max(np.ptp(act[s:t + 1][:, ja], axis=0))) if ja else 0.0
            d_obs = float(np.max(np.ptp(obs[s:t + 1][:, ja], axis=0))) if ja else 0.0
            d_act_deg = d_act * 180 / np.pi
            d_obs_deg = d_obs * 180 / np.pi

            if d_act_deg < 0.5:
                verdict = "A 链路侧：主臂数据也冻结 ⇒ 查 0x60 / USB"
            elif d_obs_deg < 0.5:
                verdict = "B 从臂侧：目标在变但从臂不动 ⇒ 查车端固件/伺服"
            else:
                verdict = "跟随滞后（两者都在动，只是慢）"
            print(f"  {k:<4}{ts[s]:>8.2f}s{dur:>7.1f}s {','.join(jj):<18}"
                  f"{d_act_deg:>11.2f}°{d_obs_deg:>11.2f}°   {verdict}")

    # ---------- 4. ★ 冻结判据：逐位完全相同的连续帧 ----------
    # 为什么需要它：上面【②】用 "Δaction ≈ 0" 判"链路侧"是**不充分**的 ——
    #   操作手停住不动时 Δaction 也是 0。两者必须分开，而区分点很干净：
    #     · **数据冻结**：下发的 action 是"沿用上一次测量"的**同一个浮点值** ⇒ **逐位完全相同**
    #     · **手停住**：舵机编码器仍在抖 ⇒ 每帧至少差几个 bit
    #   （我们的 stale 回退返回的是 `dict(self._last_measured)`，值原样copy ⇒ 必然逐位相同）
    print("\n【④ 冻结判据：action / observation.state 逐位完全相同的连续帧】")
    print("   （数据冻结 ⇒ 逐位相同；手停住 ⇒ 编码器仍抖动，不会逐位相同）\n")

    def longest_identical(arr: np.ndarray) -> tuple[int, int, int]:
        """返回 (最长连续相同段的长度, 起始下标, 该段内是否全行都相同)。"""
        if len(arr) < 2:
            return 0, 0, 0
        same = np.all(arr[1:] == arr[:-1], axis=1)
        best_len, best_start, cur, start = 0, 0, 0, 0
        for i, s in enumerate(same):
            if s:
                if cur == 0:
                    start = i
                cur += 1
                if cur > best_len:
                    best_len, best_start = cur, start
            else:
                cur = 0
        return best_len, best_start, best_len

    print(f"  {'episode':<9}{'action 冻帧':>12}{'出现在':>10}"
          f"{'该段从臂位移':>14}   判读")
    print("  " + "-" * 74)
    any_frozen = False
    for e in sorted(set(ep.tolist())):
        idx = np.where(ep == e)[0]
        if len(idx) == 0:
            continue
        la, sa, _ = longest_identical(act[idx])
        lo, so, _ = longest_identical(obs[idx])
        t_at_a = ts[idx[sa]] if la else 0.0
        # ★ 关键补充：冻结段里从臂动了多少？
        #   动得多 ⇒ 从臂在"追赶一个静止的目标"（复位阶段拖太快留下的滞后，属正常）
        #   也不动 ⇒ 两边都静止（操作手在停顿，也正常）
        #   两者都不是"断联"。**真正的断联特征应是 action 在变、state 不变**，
        #   那正好是【②】里判为 "B 从臂侧" 的窗口。
        if la:
            seg = obs[idx[sa:sa + la + 1]]
            move = float(np.max(np.ptp(seg, axis=0))) * 180 / np.pi
        else:
            move = 0.0
        if la / args.fps >= 0.3:
            if move > 2.0:
                verdict = (f"从臂在追赶静止目标（位移 {move:.1f}°）⇒ 复位阶段积累的滞后，"
                           "非断联")
            else:
                verdict = f"两侧都静止（操作手停顿）⇒ 正常，非断联"
            any_frozen = True
        else:
            verdict = "✅ 无异常冻结段"
        print(f"  ep{int(e):<7}{la:>11}帧{t_at_a:>9.2f}s{move:>13.1f}°   {verdict}")

    # ---------- 5. ★ episode 边界 vs 中段 ----------
    print("\n【⑤ 误差集中在哪里？episode 开头 vs 中段】")
    print("   （你的假设是「每次进入新 episode 就断几秒」—— 这一节直接验证它）\n")
    print(f"  {'episode':<9}{'前0.5s':>10}{'前1s':>10}{'前2s':>10}{'2s后':>10}   判读")
    print("  " + "-" * 66)
    for e in sorted(set(ep.tolist())):
        idx = np.where(ep == e)[0]
        if len(idx) == 0:
            continue
        e_deg = np.abs(err[idx][:, cmp_idx]) * 180 / np.pi   # ★ 只用可比列（排除夹爪口径）
        per_frame = e_deg.max(axis=1)
        n = len(idx)
        def seg(sec: float) -> float:
            k = min(int(sec * args.fps), n)
            return float(per_frame[:k].mean()) if k else float("nan")
        head05, head1, head2 = seg(0.5), seg(1.0), seg(2.0)
        tail = float(per_frame[int(2 * args.fps):].mean()) if n > 2 * args.fps else float("nan")
        if not np.isnan(head2) and not np.isnan(tail) and head2 > tail * 2.0 and head2 > 1.5:
            v = f"⚠️ 开头明显更差（{head2:.1f}° vs 中段 {tail:.1f}°）"
        else:
            v = "✅ 开头与中段相当"
        print(f"  ep{int(e):<7}{head05:>9.2f}°{head1:>9.2f}°{head2:>9.2f}°{tail:>9.2f}°   {v}")

    # ---------- 6. 最差关节的时间线 ----------
    j = worst_idx
    print(f"\n【⑥ 最差关节 {worst_joint} 的时间线（每 0.5 s 取一点，只打误差 > "
          f"{args.thr_deg}° 的段）】")
    print(f"  {'t(s)':>7}{'action°':>10}{'state°':>10}{'误差°':>10}{'Δaction/帧°':>13}")
    print("  " + "-" * 52)
    step = max(1, int(args.fps * 0.5))
    shown = 0
    for i in range(0, len(act), step):
        e_deg = abs(err[i, j]) * 180 / np.pi
        if e_deg <= args.thr_deg:
            continue
        d = abs(act[min(i + 1, len(act) - 1), j] - act[i, j]) * 180 / np.pi
        print(f"  {ts[i]:>7.2f}{act[i, j] * 180 / np.pi:>10.2f}"
              f"{obs[i, j] * 180 / np.pi:>10.2f}{e_deg:>10.2f}{d:>13.3f}")
        shown += 1
        if shown >= 40:
            print("  ... (只显示前 40 行)")
            break
    if shown == 0:
        print("  (该关节误差始终在阈值内)")

    print("\n" + "=" * 92)
    print("  判读口诀：Δaction/帧 ≈ 0 而误差很大  ⇒ 链路问题（主臂数据没更新）")
    print("            Δaction/帧 明显 > 0 而 state 不动 ⇒ 从臂/车端问题")
    print("=" * 92)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
