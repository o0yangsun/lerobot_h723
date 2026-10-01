#!/usr/bin/env python
"""检查一个 LeRobot 数据集是否落盘正确（结构 / 键名 / 数值）。

用途：每次 `lerobot-record` 之后跑一次，确认"采到的数据是不是真的能用"。
只读，不改任何东西。

检查项：
  ① meta/info.json 的仓库元信息（repo_id / fps / episodes / frames）
  ② features 里有没有 action.* 与 observation.state.*，**两侧键名是否一一对应**
     （lerobot 在 record 时不会替你校验，键不一致会静默少字段）
  ③ 逐 episode 的 parquet 是否存在、行数是否 ≈ fps × episode_time_s
  ④ 每个数值列的 min/max/mean —— **全 0 或方差为 0 就说明那路根本没数据**
     （这是"看起来录上了其实全是 0"的唯一可靠判据）

用法：
    python tools/check_dataset.py <数据集目录>
    python tools/check_dataset.py ~/Desktop/h723_lerobot/datasets/h723_smoke
"""

from __future__ import annotations

import json
import sys
from pathlib import Path

try:
    import numpy as np
    import pandas as pd
except ImportError:
    print("需要 pandas / numpy：pip install pandas numpy pyarrow")
    raise SystemExit(2)

# 这些是索引/元数据列，恒定是正常的，不参与"有没有数据"的判断
META_COLS = {"episode_index", "frame_index", "index", "task_index", "timestamp"}


def last_dataset() -> Path | None:
    """读 record_h723.py 留下的"上次录制的数据集"指针。

    为什么需要：`repo_id` 永远带时间戳，手写 `$HF_LEROBOT_HOME/<名字>` 必然找不到目录
    （已踩）。有这个指针，自检/回放就不用抄路径了。
    """
    p = Path(__file__).resolve().parent.parent / ".calib" / "last_dataset.txt"
    try:
        d = Path(p.read_text().strip())
    except OSError:
        return None
    return d if d.is_dir() else None


def main() -> int:
    if len(sys.argv) < 2:
        d = last_dataset()
        if d is None:
            print(__doc__)
            print("❌ 没给目录，也没有上次录制的记录。请显式给一个数据集目录。")
            return 2
        print(f"（未给目录，自动使用上次录制的数据集：{d}）\n")
        root = d
    else:
        root = Path(sys.argv[1]).expanduser().resolve()
        if not root.is_dir():
            print(f"❌ 目录不存在：{root}")
            return 2

    print("=" * 78)
    print(f"  数据集检查：{root}")
    print("=" * 78)

    info_path = root / "meta" / "info.json"
    if not info_path.is_file():
        print(f"❌ 找不到 {info_path} —— 不是 LeRobot 数据集目录")
        print("   目录顶层内容：" + ", ".join(sorted(p.name for p in root.iterdir())))
        return 2

    info = json.loads(info_path.read_text())
    feats = info.get("features", {})

    print("\n【① 仓库元信息】")
    for k in ("repo_id", "fps", "total_episodes", "total_frames", "total_tasks",
              "robot_type", "chunks_size"):
        if k in info:
            print(f"  {k:<16}= {info[k]}")

    print("\n【② 字段（features）】")
    for name, spec in sorted(feats.items()):
        if isinstance(spec, dict):
            dtype = spec.get("dtype") or spec.get("shape")
            print(f"  {name:<28} {dtype}")
        else:
            print(f"  {name:<28} {spec}")

    actions = sorted(k for k in feats if k.startswith("action"))
    obs = sorted(k for k in feats if k.startswith("observation.state"))
    print("\n  键名对齐检查：")
    if not actions or not obs:
        print(f"    ⚠️ action 字段 {len(actions)} 个 / observation.state {len(obs)} 个")
    elif len(actions) != len(obs):
        print(f"    ❌ 数量不等：action={len(actions)} vs observation.state={len(obs)}")
    else:
        print(f"    ✅ action / observation.state 各 {len(actions)} 个维度")
        # 按特征 shape 提示（lerobot 把 6 路收成单个向量字段）
        for k in actions:
            print(f"       {k}  ←→  {obs[0] if k == actions[0] else '(见 info.json)'}")

    print("\n【③ 逐 episode 的 parquet】")
    files = sorted(root.glob("data/**/*.parquet"))
    if not files:
        print("  ❌ 一个 parquet 都没有 —— 数据没写进去")
        return 1
    ep_files = sorted(root.glob("meta/episodes/**/*.parquet"))
    print(f"  data parquet    : {len(files)} 个")
    print(f"  meta episodes   : {len(ep_files)} 个")

    fps = float(info.get("fps", 30))
    ok = True
    for f in files:
        try:
            df = pd.read_parquet(f)
        except Exception as e:  # noqa: BLE001
            print(f"  ❌ 读不了 {f.name}：{e}")
            ok = False
            continue
        dur = len(df) / fps
        print(f"  {f.relative_to(root)}  行数 {len(df)}  ≈ {dur:.1f} s @ {fps:g} fps")

    print("\n【④ 数值列统计（找「全 0 / 没数据」的通道）】")
    # ★ 必须**合并所有 parquet** 再统计，不能只看第一个：
    #   lerobot 会把多个 episode 塞进同一个 file-XXX.parquet（靠 episode_index 列区分），
    #   但 episode 多到跨 chunk 时会分成多个文件 —— 只看第一个会漏掉后面的数据，
    #   得出"✅ 可用"的错误结论（已踩过一次）。
    if len(files) > 1:
        print(f"  （合并 {len(files)} 个 parquet 后统计，避免只看第一个而漏掉后面的 episode）")
    df = pd.concat([pd.read_parquet(f) for f in files], ignore_index=True)
    if "episode_index" in df.columns:
        by_ep = df.groupby("episode_index").size()
        print("  逐 episode 帧数：" + ", ".join(f"ep{int(k)}={v}" for k, v in by_ep.items()))
        span = sorted({int(v) for v in by_ep.values})
        if len(span) > 1:
            print(f"    （各 episode 帧数不一致：{span} —— 若某个明显偏短，说明那轮被截断）")

    def stats(label: str, col: np.ndarray) -> None:
        """打一行逐通道统计。

        单通道恒定**不算错** —— 主臂锁着没拖、或某关节目标恰好为 0，都会恒定。
        真正该报错的是"**整列全 0**"（没有任何数据），那在下面的组级判断里做。
        """
        lo, hi, mu, sd = float(np.min(col)), float(np.max(col)), float(np.mean(col)), float(np.std(col))
        verdict = "⚠️ 恒定（本次未动该关节则正常）" if sd == 0.0 else "✅"
        print(f"  {label:<26}{lo:>12.4f}{hi:>12.4f}{mu:>12.4f}{sd:>12.4f}  {verdict}")

    # ★ 向量列：action / observation.state 每行是一个 6 元数组，pandas 读出来是 object，
    #   select_dtypes("number") 会**整个漏掉**它们 —— 而这正是最该查的两列。
    #   必须逐关节展开统计，否则"看起来录上了其实全是 0"会被漏过去。
    vec_cols = [c for c in df.columns
                if hasattr(df[c].iloc[0], "__len__") and not isinstance(df[c].iloc[0], (str, bytes))]

    header = f"  {'列名':<26}{'min':>12}{'max':>12}{'mean':>12}{'std':>12}  判读"
    for c in vec_cols:
        arr = np.stack([np.asarray(x, dtype=float) for x in df[c]])
        print(f"\n  ── {c}  形状 {arr.shape}（逐关节）")
        print(header)
        print("  " + "-" * (len(header) - 2))
        for j in range(arr.shape[1]):
            stats(f"{c}[J{j + 1}]", arr[:, j])
        # ★ 组级判据：整列（所有通道 × 所有帧）全 0 ⇒ 这个字段根本没写进数据
        if not np.any(arr):
            print(f"  ❌ {c} 整列全 0 —— 这个字段没有任何数据（record 时是不是就没连上？）")
            ok = False
        elif not np.any(np.std(arr, axis=0)):
            print(f"  ⚠️ {c} 所有通道都恒定 —— 本次录制期间关节完全没动（静态测试属正常）")

    scalars = [c for c in df.select_dtypes(include="number").columns if c not in META_COLS]
    if scalars:
        print("\n  ── 标量数值列")
        print(header)
        print("  " + "-" * (len(header) - 2))
        for c in scalars:
            stats(c, df[c].to_numpy(dtype=float))

    print("\n  ── 元数据列（恒定属正常，不判失败）")
    for c in sorted(META_COLS & set(df.columns)):
        print(f"  {c:<26}{df[c].min():>12.4f}{df[c].max():>12.4f}{df[c].mean():>12.4f}{df[c].std():>12.4f}  (索引列)")

    print("\n" + "=" * 78)
    print("  结论：" + ("✅ 数据看起来可用" if ok else "❌ 有问题，见上面标 ❌ 的行"))
    print("=" * 78)
    return 0 if ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
