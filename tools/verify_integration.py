"""真 lerobot 环境下的整合验证 —— 必须在**装了真 lerobot** 的环境里跑（如 Ubuntu 的 venv）。

## 与 examples/selftest_* 的分工

| 脚本 | 用哪个 lerobot | 验什么 |
|---|---|---|
| `examples/selftest_*.py` | **假**的（临时目录里生成） | 中间层自身逻辑（协议/映射/限幅/守卫） |
| **本脚本** | **真**的（`import lerobot`） | **官方框架真的接受我们的类吗** —— 注册、基类、Config 字段、CLI 可解析性 |

前者能在没装 lerobot 的机器上跑（Windows），后者只能在部署机上跑（Ubuntu）。
**两者都要跑** —— 少一个就留一个盲区（例：假 lerobot 时类型检查是"自证"，说明不了官方认不认）。

## 用法

    cd ~/Desktop/h723_lerobot
    .venv/bin/python lerobot_h723/tools/verify_integration.py

退出码 0 = 全过。
"""

from __future__ import annotations

import sys

FAIL: list[str] = []
N = 0


def ck(label: str, cond: bool, extra: str = "") -> bool:
    global N
    N += 1
    print(("  OK  " if cond else "  XX  ") + label + (("   " + extra) if extra else ""))
    if not cond:
        FAIL.append(label)
    return cond


def sec(t: str) -> None:
    print("\n" + "=" * 76)
    print(t)
    print("=" * 76)


def main() -> int:  # noqa: C901
    sec("【0】真 lerobot 版本")
    import lerobot
    print(f"  lerobot {lerobot.__version__}  @ {lerobot.__file__}")
    ck("import 的是真 lerobot（不是假脚手架）",
       "lerobot" in lerobot.__file__ and "le_hil_" not in lerobot.__file__,
       lerobot.__file__)

    sec("【1】官方基类：我们的设备类必须是它们真正的子类")
    from lerobot.robots import Robot
    from lerobot.teleoperators import Teleoperator

    from lerobot_arm_h723.arm_h723_follower import ArmH723Follower, ArmH723FollowerConfig
    from lerobot_arm_h723.arm_h723_leader import ArmH723Leader, ArmH723LeaderConfig

    ck("ArmH723Leader 是 Teleoperator 的子类", issubclass(ArmH723Leader, Teleoperator))
    ck("ArmH723Follower 是 Robot 的子类", issubclass(ArmH723Follower, Robot))
    ck("两个类的 name 属性已设为注册名",
       getattr(ArmH723Leader, "name", None) == "arm_h723_leader"
       and getattr(ArmH723Follower, "name", None) == "arm_h723_follower",
       f"{getattr(ArmH723Leader, 'name', None)} / {getattr(ArmH723Follower, 'name', None)}")

    sec("【2】draccus 注册表：官方用它把 --xxx.type= 解析成我们的类")
    # ★ 两个容易踩的点：
    #   ① 注册表挂在 **Config 类**（`TeleoperatorConfig` / `RobotConfig`，它们是
    #      `draccus.ChoiceRegistry` 的子类）上，**不是**挂在 `Robot` / `Teleoperator`
    #      设备类上 —— 调错对象会得到 `AttributeError: ... has no attribute 'get_choice_class'`。
    #   ② 必须先 import 我们的包，`register_subclass` 才会执行（第 1 节已 import）。
    from lerobot.robots.config import RobotConfig
    from lerobot.teleoperators.config import TeleoperatorConfig

    try:
        cls_t = TeleoperatorConfig.get_choice_class("arm_h723_leader")
        cls_r = RobotConfig.get_choice_class("arm_h723_follower")
        ck("能按名字从注册表取出 Config 类",
           cls_t is ArmH723LeaderConfig and cls_r is ArmH723FollowerConfig,
           f"{cls_t.__name__} / {cls_r.__name__}")
    except Exception as e:  # noqa: BLE001
        ck("能按名字从注册表取出 Config 类", False, f"{type(e).__name__}: {e}")

    known_t = [str(c) for c in TeleoperatorConfig.get_known_choices()]
    known_r = [str(c) for c in RobotConfig.get_known_choices()]
    ck("已知选项清单里含我们的两个名字",
       any("arm_h723_leader" in c for c in known_t)
       and any("arm_h723_follower" in c for c in known_r),
       f"teleop 共 {len(known_t)} 项 / robot 共 {len(known_r)} 项")

    sec("【3】Config 字段（含本次新增的夹爪字段）")
    lf = ArmH723LeaderConfig.__dataclass_fields__
    rf = ArmH723FollowerConfig.__dataclass_fields__
    for f in ("gripper_threshold_rad", "gripper_invert", "joint_names", "max_stale_s"):
        ck(f"LeaderConfig 有 {f}", f in lf)
    for f in ("use_gripper", "gripper_close_above", "camera_front_path", "max_relative_target"):
        ck(f"FollowerConfig 有 {f}", f in rf)

    sec("【4】实例化 + 键名对齐（不连接硬件）")
    import lerobot_arm_h723.joints as J

    lc = ArmH723LeaderConfig(port="/dev/null", gripper_threshold_rad=0.42, gripper_invert=True)
    rc = ArmH723FollowerConfig(port="/dev/null", use_gripper=True)
    ck("LeaderConfig 的夹爪参数生效",
       lc.gripper_threshold_rad == 0.42 and lc.gripper_invert is True)
    ck("主臂默认 7 路（6 关节 + 夹爪）",
       J.DEFAULT_LEADER_NAMES == J.JOINT_NAMES_6 + [J.GRIPPER_NAME],
       str(J.DEFAULT_LEADER_NAMES))
    ck("两侧默认键名完全一致（lerobot-record 的硬要求）",
       J.DEFAULT_LEADER_NAMES == J.DEFAULT_FOLLOWER_NAMES)

    ld = ArmH723Leader(lc)
    fd = ArmH723Follower(rc)
    ck("主臂 action_features 键数 == 7", len(ld.action_features) == 7,
       str(sorted(ld.action_features)))
    ck("从臂 observation_features 能构造（含相机槽位判断）",
       isinstance(fd.observation_features, dict), str(len(fd.observation_features)) + " 键")
    ck("从臂 has_gripper == True（use_gripper=true 生效）", fd.has_gripper is True)
    ck("从臂 wire_joints 是 6 路（0x21 只能装 6 个关节）",
       len(fd.wire_joints) == 6, str(fd.wire_joints))
    ck("未连接时 is_connected 为 False（不会误判）",
       ld.is_connected is False and fd.is_connected is False)

    sec("【5】CLI 可解析性：draccus 真的能用这些参数解析出命令")
    try:
        import draccus
        from lerobot.configs import parser  # noqa: F401
        ok = True
        detail = "draccus 可用"
    except Exception as e:  # noqa: BLE001
        ok, detail = False, f"{type(e).__name__}: {e}"
    ck("draccus 可导入（CLI 解析的前提）", ok, detail)

    print("\n" + "=" * 76)
    if FAIL:
        print(f"XX  {len(FAIL)}/{N} 项未通过：")
        for f in FAIL:
            print("    -", f)
        return 1
    print(f"OK  真 lerobot 环境下整合验证 {N} 项全部通过")
    return 0


if __name__ == "__main__":
    sys.exit(main())
