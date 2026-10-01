#!/usr/bin/env bash
# 一键验证 H723 工作环境 —— **全程不碰机械臂**，只是把环境展开给你看 + 试加载数据集。
#
#   bash ~/Desktop/h723_lerobot/lerobot_h723/tools/verify_env.sh [数据集名] [episode]
#
# 为什么需要它：长命令里的变量（$H723_FOLLOWER_PORT / $H723_DISCOVER）看起来
# 和手写的字面量"结构不一样"，容易怀疑抄错。这个脚本把展开后的样子打出来，
# 并且真的去加载一次数据集 —— 也就是之前报 FileNotFoundError 的那一步。

set -u
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

# ---- 加载环境（顺带把它的横幅收掉，免得混在输出里）----
source "$HERE/h723_env.sh" > /dev/null

REPO="${1:-}"
EP="${2:-0}"

echo "==============================================================="
echo "  1) 展开后的 lerobot-replay 命令"
echo "     （应与手写长参数【完全等价】）"
echo "==============================================================="
if [ -n "$REPO" ]; then
  echo "  lerobot-replay \\"
  echo "      --robot.type=arm_h723_follower \\"
  echo "      --robot.port=$H723_FOLLOWER_PORT \\"
  echo "      $H723_DISCOVER \\"
  echo "      --dataset.repo_id=$REPO \\"
  echo "      --dataset.episode=$EP"
else
  echo "  （没给数据集名；用法：verify_env.sh <数据集名> [episode]）"
fi

echo
echo "==============================================================="
echo "  2) 环境关键变量"
echo "==============================================================="
printf '  %-18s = %s\n' "HF_LEROBOT_HOME" "$HF_LEROBOT_HOME"
printf '  %-18s = %s\n' "HF_HUB_OFFLINE" "$HF_HUB_OFFLINE"
printf '  %-18s = %s\n' "ALL_PROXY" "${ALL_PROXY:-(空 ✅)}"
printf '  %-18s = %s\n' "python" "$(command -v python)"

echo
echo "==============================================================="
echo "  3) 串口设备"
echo "==============================================================="
for d in "$H723_LEADER_PORT" "$H723_FOLLOWER_PORT"; do
  if [ -e "$d" ]; then printf '  ✅ %s\n' "$d"; else printf '  ❌ %s 不存在\n' "$d"; fi
done

echo
echo "==============================================================="
echo "  4) 数据集能否加载（不碰机械臂）"
echo "==============================================================="
if [ -z "$REPO" ]; then
  echo "  （跳过）"
else
  "$H723_ROOT/.venv/bin/python" - "$REPO" "$EP" <<'PY'
import os, sys
from pathlib import Path

repo, ep = sys.argv[1], int(sys.argv[2])
root = Path(os.environ["HF_LEROBOT_HOME"]) / repo
print(f"  查找路径 : {root}")
if not root.is_dir():
    print("  ❌ 目录不存在 —— 检查 HF_LEROBOT_HOME 与数据集名")
    print("     现有数据集：" + ", ".join(sorted(p.name for p in root.parent.iterdir() if p.is_dir())))
    raise SystemExit(1)
print("  ✅ 目录存在")

from lerobot.datasets import LeRobotDataset

ds = LeRobotDataset(repo, episodes=[ep])
feats = list(ds.meta.features)
print(f"  ✅ 加载成功：episode {ep} 共 {len(ds)} 帧 · fps={ds.meta.fps}")
print(f"     features：{', '.join(sorted(feats))}")
imgs = [f for f in feats if f.startswith("observation.images")]
print(f"     图像字段：{imgs if imgs else '(无，纯关节数据集)'}")
PY
fi

echo
echo "==============================================================="
echo "  ✅ 全绿即可直接跑 4) 上面打印的那条 lerobot-replay 命令"
echo "     ⚠️ replay 会真的驱动从臂，先清场"
echo "==============================================================="
