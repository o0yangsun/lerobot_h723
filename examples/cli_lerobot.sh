#!/usr/bin/env bash
# ============================================================================================
# 用 lerobot 的 4 个脚本驱动本套硬件 —— 完整命令行示例
#
# 前提（见 README 的「上手顺序」）：
#   1) 已 pip install -e 本目录，且当前环境里有 lerobot
#   2) 主臂板 + 车端两张 USB 都插在本机，串口号按实际改
#   3) 车端 sw3 = 上位机/PC 档，sw1 = 使能（从臂侧 PC 控制不了这两个开关）
#   4) 主臂若要用 HIL 对齐，需要板子处于锁定态（按板上按键 / --teleop.auto_enable=true）
#
# ★ 关键：`--robot.discover_packages_path` / `--teleop.discover_packages_path`
#    是 lerobot 官方的插件加载入口（`lerobot/configs/parser.py: load_plugin`），
#    有了它**不需要改 lerobot 源码**。两个都写或只写一个都行（加载一次两个类都会注册）。
# ============================================================================================
set -euo pipefail

LEADER_PORT="${LEADER_PORT:-/dev/ttyACM0}"
FOLLOWER_PORT="${FOLLOWER_PORT:-/dev/ttyACM1}"
PKG="lerobot_arm_h723"

# 主从两侧共用的口径（今天：6 关节、无夹爪）
COMMON=(
  --robot.discover_packages_path="$PKG"
  --teleop.discover_packages_path="$PKG"
  --teleop.type=arm_h723_leader
  --teleop.port="$LEADER_PORT"
  --robot.type=arm_h723_follower
  --robot.port="$FOLLOWER_PORT"
  --robot.use_gripper=false
  --robot.id=arm_h723
)

usage() {
  cat <<'EOF'
用法: cli_lerobot.sh <命令> [额外参数...]

命令:
  teleop    遥操作（只跑链路，不记录）
  record    采集数据集（需要 HF 账号，见 --dataset.repo_id）
  train     训练策略（需先有数据集）
  rollout   部署/推理（模型驱动从臂）
  dagger    人在回路（DAgger/RaC，模型跑 + 人手介入）
  info      环境自检

示例:
  LEADER_PORT=/dev/ttyACM0 FOLLOWER_PORT=/dev/ttyACM1 ./cli_lerobot.sh teleop
  ./cli_lerobot.sh record --dataset.repo_id=<你的HF用户名>/first_pick --dataset.num_episodes=30
EOF
}

CMD="${1:-}"
shift || true

case "$CMD" in
  # ------------------------------------------------------------------ 遥操作
  teleop)
    # 这一步就能暴露所有协议问题，先跑通它再谈采集。
    # ⚠️ 与 SO-101 不同：本套的主从不是同构的，透传模式下两侧角度不是同一个数，
    #    但"动起来且方向一致"就说明链路没问题。
    lerobot-teleoperate "${COMMON[@]}" \
      --fps=30 \
      "$@"
    ;;

  # ------------------------------------------------------------------ 采集
  record)
    # 采集时建议挂上标定映射（先跑 examples/calibrate_mapping.py 生成）
    # 相机接上后加上：
    #   --robot.camera_front_index=0 --robot.camera_wrist_index=2
    lerobot-record "${COMMON[@]}" \
      --robot.mapping_mode=affine \
      --robot.mapping_file=./arm_h723_affine.json \
      --dataset.num_episodes=30 \
      --dataset.fps=30 \
      --dataset.single_task="pick up the object" \
      --display_data=true \
      "$@"
    ;;

  # ------------------------------------------------------------------ 训练
  train)
    # 训练不碰硬件，只要数据集在。
    # 关节+夹爪的 state/action 维度由数据集本身决定，不需要"适配"。
    lerobot-train \
      --dataset.repo_id="${DATASET_ID:?请先设置 DATASET_ID 环境变量，如 export DATASET_ID=你的用户名/first_pick}" \
      --policy.type=act \
      --output_dir=outputs/train/arm_h723_act \
      --job_name=arm_h723_act \
      --policy.device=cuda \
      --wandb.enable=false \
      "$@"
    ;;

  # ------------------------------------------------------------------ 推理
  rollout)
    # 推理时**不走 0x0302**（那条 30 Hz 的图传链路），而是直接 USB → 车端 → CAN，
    # 所以推理频率不受 30 Hz 限制。
    lerobot-rollout "${COMMON[@]}" \
      --strategy.type=base \
      --robot.mapping_mode=affine \
      --robot.mapping_file=./arm_h723_affine.json \
      --policy.path="${POLICY_PATH:?请设置 POLICY_PATH，如 outputs/train/arm_h723_act/checkpoints/last/pretrained_model}" \
      --task="pick up the object" \
      --duration=60 \
      "$@"
    ;;

  # ------------------------------------------------------------------ 人在回路（DAgger / RaC）
  dagger)
    # 模型跑的时候人手介入纠正，介入片段自动进数据集。
    #
    # ⚠️ 这条链路要求**主臂可被驱动**（lerobot 会在你按暂停时把主臂插值到从臂当前位姿）：
    #     · 主臂板固件已经支持（0x61/0x62/0x63），本包也实现了 send_feedback
    #     · 但固件要求主臂先处于【锁定态】才会接受 0x61 —— 所以要 --teleop.auto_enable=true，
    #       或者提前按板上按键锁定
    #     · 被驱动的**速度由板子决定**：固件 usb_pc_write_speed 默认 170 ≈ 12 °/s，
    #       所以大幅度对齐会比较慢（50° 约 4 s）。想快就在板上把那个变量调大。
    lerobot-rollout "${COMMON[@]}" \
      --strategy.type=dagger \
      --robot.mapping_mode=affine \
      --robot.mapping_file=./arm_h723_affine.json \
      --teleop.enable_feedback=true \
      --teleop.auto_enable=true \
      --policy.path="${POLICY_PATH:?请设置 POLICY_PATH}" \
      --task="pick up the object" \
      "$@"
    ;;

  # ------------------------------------------------------------------ 自检
  info)
    lerobot-info
    echo
    echo "--- 协议层自检（不需要硬件）---"
    python "$(dirname "$0")/selftest_protocol.py"
    ;;

  *)
    usage
    exit 1
    ;;
esac
