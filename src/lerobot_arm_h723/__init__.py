"""lerobot_arm_h723 —— 让 lerobot 驱动「自定义控制器(主臂) + 车端(从臂)」的中间层。

链路（两条独立的 USB CDC）：

    ┌──────────────┐  USB CDC (0x60/0x61/0x62/0x63)  ┌────────────┐
    │ 主臂板 H723  │ <────────────────────────────>  │            │
    │ 6×STS3215    │                                  │     PC     │
    └──────┬───────┘                                  │  (lerobot) │
           │ USART10 0x0302 @30Hz（比赛用的 A 路线，  │            │
           │ 与本包无关，本包不动它）                 │            │
           ▼                                           │            │
    ┌──────────────┐  USB CDC (0x20/0x21)             │            │
    │ 车端 H723    │ <────────────────────────────>   │            │
    │ 7×达妙电机   │                                  └────────────┘
    └──────────────┘

## 怎么用

```bash
# 1) 安装（在已激活的 lerobot 环境里）
pip install -e /path/to/lerobot_h723

# 2) 跑（discover_packages_path 是 lerobot 官方的插件加载入口，不用改 lerobot 源码）
lerobot-teleoperate \
  --robot.type=arm_h723_follower  --robot.port=/dev/ttyACM1 \
  --teleop.type=arm_h723_leader   --teleop.port=/dev/ttyACM0 \
  --robot.discover_packages_path=lerobot_arm_h723 \
  --teleop.discover_packages_path=lerobot_arm_h723
```

也可以直接 `import lerobot_arm_h723` 把两个类都用上（见 `examples/`）。

## 一个刻意的宽松点

`lerobot` 不在环境里时（比如只想跑 `examples/selftest_protocol.py` 验证协议层），
本包仍可导入，只是两个设备类不可用 —— 真正用到它们时会给出明确的 ImportError。
判断很严格：**只有** `ModuleNotFoundError(name="lerobot")` 才被容忍，
其它 ImportError（拼错符号、缺 lerobot 子模块…）一律照常抛出，不会被掩盖。
"""

from __future__ import annotations

import logging

from .joints import DEFAULT_FOLLOWER_NAMES, DEFAULT_LEADER_NAMES, GRIPPER_NAME, pos_key

_LEROBOT_MISSING: Exception | None = None

try:
    import lerobot  # Check optional framework before importing device dependencies.
    from .arm_h723_follower import ArmH723Follower, ArmH723FollowerConfig
    from .arm_h723_leader import ArmH723Leader, ArmH723LeaderConfig
except ModuleNotFoundError as e:  # pragma: no cover
    # 只容忍"压根没装 lerobot"这一种情况；其它导入错误必须暴露出来，
    # 否则插件静默注册失败，用户只会看到"unknown type arm_h723_leader"，极难排查。
    if getattr(e, "name", None) != "lerobot":
        raise
    _LEROBOT_MISSING = e
    ArmH723Follower = None  # type: ignore[assignment]
    ArmH723FollowerConfig = None  # type: ignore[assignment]
    ArmH723Leader = None  # type: ignore[assignment]
    ArmH723LeaderConfig = None  # type: ignore[assignment]


def __getattr__(name: str):
    """设备类在缺 lerobot 时给出可读的错误，而不是 AttributeError。"""
    if name in {"ArmH723Follower", "ArmH723FollowerConfig", "ArmH723Leader", "ArmH723LeaderConfig"}:
        raise ImportError(
            f"`{name}` 需要 lerobot，但当前环境里没找到它。\n"
            "请先激活装了 lerobot 的虚拟环境（conda activate lerobot / source venv/bin/activate）再运行。\n"
            f"原始错误：{_LEROBOT_MISSING}"
        ) from _LEROBOT_MISSING
    raise AttributeError(name)


__all__ = [
    "ArmH723Follower",
    "ArmH723FollowerConfig",
    "ArmH723Leader",
    "ArmH723LeaderConfig",
    "DEFAULT_FOLLOWER_NAMES",
    "DEFAULT_LEADER_NAMES",
    "GRIPPER_NAME",
    "pos_key",
    "check_key_alignment",
]

__version__ = "0.1.0"


def check_key_alignment(robot, teleop, strict: bool = False) -> tuple[list[str], list[str]]:
    """检查主从两侧的 action 键是否对得上。

    为什么必须检查：`lerobot-record` 用 `robot.action_features` 建数据集的 action 字段，
    而写进去的值来自 `teleop.get_action()`。两侧 key 不一致会直接 KeyError，
    而且报错信息不会告诉你是哪一侧的问题 —— 提前检查能省很多时间。

    Returns:
        (仅从臂有的键, 仅主臂有的键)
    """
    rk = set(robot.action_features)
    tk = set(teleop.action_features)
    if pos_key(GRIPPER_NAME) in rk & tk:
        robot_mode = getattr(getattr(robot, "config", None), "gripper_control", None)
        teleop_mode = getattr(getattr(teleop, "config", None), "gripper_control", None)
        if robot_mode is not None and teleop_mode is not None and robot_mode != teleop_mode:
            raise ValueError(f"Gripper action semantics mismatch: robot={robot_mode}, teleop={teleop_mode}")
    only_robot = sorted(rk - tk)
    only_teleop = sorted(tk - rk)

    if only_robot or only_teleop:
        msg = (
            "主从 action 键不一致：\n"
            f"  仅从臂有：{only_robot or '无'}\n"
            f"  仅主臂有：{only_teleop or '无'}\n"
            "常见原因：从臂配了 use_gripper=true 但主臂还没有夹爪舵机（或反之）。\n"
            f"建议：主臂 {len(teleop.joint_names)} 路 / 从臂 {len(robot.joint_names)} 路，"
            "把两侧 joint_names 调成一致（或把从臂 --robot.use_gripper 设成 false）。"
        )
        if strict:
            raise ValueError(msg)
        logging.getLogger(__name__).warning(msg)

    return only_robot, only_teleop
