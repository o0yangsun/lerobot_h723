#!/usr/bin/env bash
# H723 / lerobot 工作环境变量 —— 用 source 加载，避免三处反复踩的坑。
#
#   source ~/Desktop/h723_lerobot/lerobot_h723/tools/h723_env.sh
#
# 它解决的三件事：
#   ① HF_LEROBOT_HOME 路径抄错（正确是 .../h723_lerobot/datasets，
#      少写一层 h723_lerobot 就会去连 HuggingFace Hub）
#   ② 那个 socks 代理：`ALL_PROXY=socks://127.0.0.1:7897/` 会让 httpx 直接
#      `ValueError: Unknown scheme for proxy URL`。我们全程只用本地数据集，
#      根本不需要联网，所以直接把代理清掉并禁止访问 Hub。
#   ③ 每次都要敲 .venv/bin/ 前缀。
#
# ⚠️ 本脚本改的是**当前 shell**（所以必须 source，不能直接执行）。
#    想撤销：开一个新终端即可。

H723_ROOT="/home/nhs/Desktop/h723_lerobot"

export H723_ROOT
export HF_LEROBOT_HOME="${H723_ROOT}/datasets"

# ★ 关键护栏：只做本地数据集 ⇒ 禁止联网。
#   好处不只是"快"，更重要的是：**数据集路径写错时会立刻报
#   "offline mode is enabled"，而不是绕去连 Hub 然后被代理搞崩。**
export HF_HUB_OFFLINE=1
export HF_DATASETS_OFFLINE=1

# 清掉可能从桌面会话继承来的代理（httpx 不支持 socks:// 会直接抛 ValueError）
unset ALL_PROXY all_proxy HTTP_PROXY http_proxy HTTPS_PROXY https_proxy 2>/dev/null || true

# venv 与包路径
export PATH="${H723_ROOT}/.venv/bin:${PATH}"
export PYTHONPATH="${H723_ROOT}/lerobot_h723/src:${PYTHONPATH:-}"

# 缩短 lerobot-* 的命令（我们的设备类不是官方前缀命名的，必须显式告诉它去哪找）
export H723_DISCOVER="--robot.discover_packages_path=lerobot_arm_h723"
export H723_LEADER_PORT="/dev/ttyACM-leader"
export H723_FOLLOWER_PORT="/dev/ttyACM-follower"

echo "H723 环境已加载："
echo "  H723_ROOT        = ${H723_ROOT}"
echo "  HF_LEROBOT_HOME  = ${HF_LEROBOT_HOME}"
echo "  HF_HUB_OFFLINE   = ${HF_HUB_OFFLINE}   (禁止联网，只读本地数据集)"
echo "  venv             = $(command -v python)"
echo
echo "可用别名函数（直接敲）："
echo "  h723-verify [数据集] → 环境+数据集自检（不碰机械臂，先跑这个）"
echo "  h723-record      → 一键录制（自动解析相机 + 防撞名 + 限速 0.2 + 夹爪 torque）"
echo "  h723-check       → 数据集结构与数值自检（不给参数就用上次录的）"
echo "  h723-analyze     → 跟丢/冻结分析（不给参数就用上次录的）"
echo "  h723-replay [ep] → 回放上次录的数据集（★会真的驱动从臂）"
echo "  h723-replay [ep] --home → 回放后自动回巢"
echo "  h723-gohome      → 单独把从臂送回巢位（★会真的驱动从臂）"
echo "  h723-last        → 打印上次录制的数据集目录名"
echo "  h723-cams        → 网页版摄像头预览（调焦用）"

# ★ 数据集名永远带时间戳，所以「上次录的那条」记在 lerobot_h723/.calib/last_dataset.txt，
#   由 record_h723.py 写入。下面几个函数都靠它，避免手抄路径（已踩过一次）。
#   ⚠️ 这个路径必须与三个 python 工具里的 `Path(__file__).parent.parent/.calib` 一致。
_h723_last_dir() { cat "${H723_ROOT}/lerobot_h723/.calib/last_dataset.txt" 2>/dev/null; }

h723-last()    { local d; d="$(_h723_last_dir)"; [ -n "$d" ] && basename "$d" || { echo "(还没录过)"; return 1; }; }
h723-verify()  { bash "${H723_ROOT}/lerobot_h723/tools/verify_env.sh" "$@"; }
h723-record()  { python "${H723_ROOT}/lerobot_h723/tools/record_h723.py" "$@"; }
h723-check()   { python "${H723_ROOT}/lerobot_h723/tools/check_dataset.py" "$@"; }
h723-analyze() { python "${H723_ROOT}/lerobot_h723/tools/analyze_episode.py" "$@"; }
h723-cams()    { python "${H723_ROOT}/lerobot_h723/tools/cam_web.py" "$@"; }
h723-probe()   { python "${H723_ROOT}/lerobot_h723/tools/probe_cameras.py" "$@"; }

h723-replay()  {
  local d repo ep=0 home=0 a rc
  for a in "$@"; do
    case "$a" in
      --home) home=1 ;;
      *) ep="$a" ;;
    esac
  done
  d="$(_h723_last_dir)"
  if [ -z "$d" ] || [ ! -d "$d" ]; then
    echo "❌ 找不到上次录制的数据集。先跑一次 h723-record，或手动指定："
    echo "   lerobot-replay --robot.type=arm_h723_follower --robot.port=\"\$H723_FOLLOWER_PORT\" \\"
    echo "       \$H723_DISCOVER --dataset.repo_id=<数据集名> --dataset.episode=0"
    return 1
  fi
  repo="$(basename "$d")"
  echo "回放数据集：$repo   episode=$ep"
  echo "⚠️ 会真的驱动从臂走完整条轨迹，先清场。"
  # ★★★ 夹爪必须显式开：`use_gripper` 默认 False ⇒ `has_gripper=False`
  #   ⇒ `send_action` 里 `if self.has_gripper:` 整段被跳过，
  #   数据集里明明有第 7 维 `gripper.pos` 却**一声不响地丢掉**（2026-10-19 实测踩到）。
  #   `gripper_obs_source` 用 state：回放只要动作，不需要实测夹爪位置，
  #   用 real 反而会在车端发旧格式 0x20 时直接报错。
  lerobot-replay \
      --robot.type=arm_h723_follower --robot.port="$H723_FOLLOWER_PORT" \
      $H723_DISCOVER \
      --robot.use_gripper=true --robot.gripper_control=torque \
      --robot.gripper_obs_source=state \
      --dataset.repo_id="$repo" --dataset.episode="$ep"
  rc=$?
  if [ $rc -eq 0 ]; then
    if [ "$home" = "1" ]; then
      echo
      echo "=== 回放结束 → 自动回巢 ==="
      python "${H723_ROOT}/lerobot_h723/tools/home_follower.py"
    else
      echo
      echo "=== 回放结束。从臂停在末端位置 ==="
      echo "    要收回巢位：h723-gohome      （或下次用 h723-replay $ep --home）"
    fi
  fi
  return $rc
}

# 单独回巢：与采集流程里的「巢位」语义一致（默认读上次数据集第 0 帧）
h723-gohome()  { python "${H723_ROOT}/lerobot_h723/tools/home_follower.py" "$@"; }
