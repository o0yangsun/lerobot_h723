"""用【真实 draccus】验证 CLI 参数解析 —— 不需要硬件、不需要 lerobot，但需要 draccus。

## 为什么这条必须单独测

Ubuntu 上唯一没验过的环节，就是"lerobot 的 CLI 能不能把 `--robot.xxx=...` 解析成
我们的 Config"。这一步失败 = `lerobot-teleoperate / -record / -train / -rollout`
**四个脚本全部起不来**，而且报错发生在 `@parser.wrap()` 里、还没进到我们的代码，
堆栈完全指不到 Python 侧。

`selftest_middleware.py` 用的是**简化版**假 lerobot（自己写的注册表），
它能证明"注册发生了"，却证明不了"draccus 认这个类型" —— 而后者才是真正的风险点。
本脚本用 `draccus.ChoiceRegistry` 当基类（真 lerobot 的做法），并**忠实复刻**
`lerobot/configs/parser.py: wrap()` 的解析路径。

## 用法

    pip install draccus                      # 若环境里还没有
    python examples/selftest_cli_draccus.py

    # 只看失败项
    python examples/selftest_cli_draccus.py | grep FAIL
"""

from __future__ import annotations

import sys
from dataclasses import dataclass
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

from _fake_lerobot import stage_fake_lerobot  # noqa: E402

# ★ 必须在 import 本包之前：用 draccus 版假 lerobot（默认版是简化注册表，测不出真问题）
stage_fake_lerobot(draccus_based=True)

import draccus  # noqa: E402

import lerobot_arm_h723 as pkg  # noqa: E402
from lerobot.robots.config import RobotConfig  # noqa: E402
from lerobot.teleoperators.config import TeleoperatorConfig  # noqa: E402

FAILED: list[str] = []


def check(name: str, cond: bool, extra: str = "") -> None:
    print(f"[{'PASS' if cond else 'FAIL'}] {name}" + (f"  {extra}" if extra else ""))
    if not cond:
        FAILED.append(name)


@dataclass
class _FakeScriptConfig:
    """复刻 lerobot-record 等脚本的外层结构：robot / teleop 两个 ChoiceType 字段。

    这样 `--robot.type=...` / `--teleop.type=...` 的解析路径与真实脚本一致。
    """

    robot: RobotConfig
    teleop: TeleoperatorConfig
    fps: int = 30


def _parse(args: list[str]):
    return draccus.parse(config_class=_FakeScriptConfig, args=args)


# cli_lerobot.sh 里的原样参数
BASE = [
    "--robot.type=arm_h723_follower",
    "--robot.port=/dev/ttyACM1",
    "--robot.use_gripper=false",
    "--robot.id=arm_h723",
    "--teleop.type=arm_h723_leader",
    "--teleop.port=/dev/ttyACM0",
    "--fps=30",
]


def main() -> int:
    print("=" * 78)
    print("1) ChoiceType 注册（没有它 → unknown type）")
    print("=" * 78)
    check(
        "arm_h723_follower 的 choice name 可查",
        RobotConfig.get_choice_name(pkg.ArmH723FollowerConfig) == "arm_h723_follower",
        str(RobotConfig.get_choice_name(pkg.ArmH723FollowerConfig)),
    )
    check(
        "arm_h723_leader 的 choice name 可查",
        TeleoperatorConfig.get_choice_name(pkg.ArmH723LeaderConfig) == "arm_h723_leader",
        str(TeleoperatorConfig.get_choice_name(pkg.ArmH723LeaderConfig)),
    )

    print()
    print("=" * 78)
    print("2) cli_lerobot.sh 的原样参数")
    print("=" * 78)
    try:
        cfg = _parse(BASE)
        check("teleop → arm_h723_leader", cfg.teleop.type == "arm_h723_leader", cfg.teleop.type)
        check("robot  → arm_h723_follower", cfg.robot.type == "arm_h723_follower", cfg.robot.type)
        check("robot.port", cfg.robot.port == "/dev/ttyACM1", cfg.robot.port)
        check("teleop.port", cfg.teleop.port == "/dev/ttyACM0", cfg.teleop.port)
        check("use_gripper=false 生效", cfg.robot.use_gripper is False)
        robot = pkg.ArmH723Follower(cfg.robot)
        check("从臂实例化后是 6 路", len(robot.joint_names) == 6, str(robot.joint_names))
        check("未接相机 ⇒ cameras 为空", robot.cameras == {})
    except Exception as e:  # noqa: BLE001
        check(f"基础参数解析（{type(e).__name__}: {e}）", False)

    print()
    print("=" * 78)
    print("3) 逐个字段用 CLI 传 —— draccus 类型支持的压力点")
    print("=" * 78)
    cases: list[tuple[str, str, object]] = [
        ("--robot.use_gripper=true", "use_gripper=true", lambda c: c.robot.use_gripper is True),
        (
            "--robot.max_relative_target=0.15",
            "max_relative_target 标量",
            lambda c: abs(c.robot.max_relative_target - 0.15) < 1e-9,
        ),
        (
            "--robot.max_relative_target={joint_1: 0.1, joint_6: 0.2}",
            "max_relative_target 字典",
            lambda c: isinstance(c.robot.max_relative_target, dict)
            and abs(c.robot.max_relative_target["joint_6"] - 0.2) < 1e-9,
        ),
        ("--robot.camera_front_index=0", "camera_front_index", lambda c: c.robot.camera_front_index == 0),
        ("--robot.camera_wrist_index=2", "camera_wrist_index", lambda c: c.robot.camera_wrist_index == 2),
        (
            "--robot.cameras={front: {type: opencv, index_or_path: 0, width: 640, height: 480, fps: 30}}",
            "cameras 内联 dict（会自动注册 front 相机）",
            lambda c: "front" in c.robot.cameras,
        ),
        (
            "--robot.joint_soft_limits_deg={joint_1: [-90, 90], joint_2: [-170, 0]}",
            "joint_soft_limits_deg（嵌套 dict[str, list[float]]）",
            lambda c: c.robot.joint_soft_limits_deg["joint_1"] == [-90, 90],
        ),
        (
            "--robot.mapping_inline={joint_1: [1.0, 0.0]}",
            "mapping_inline（嵌套 dict[str, list[float]]）",
            lambda c: abs(c.robot.mapping_inline["joint_1"][0] - 1.0) < 1e-9,
        ),
        (
            '--robot.joint_names=["joint_1","joint_2","joint_3","joint_4","joint_5","joint_6"]',
            "robot.joint_names（list[str] | None）",
            lambda c: len(c.robot.joint_names) == 6,
        ),
        (
            '--teleop.joint_names=["joint_1","joint_2","joint_3","joint_4","joint_5","joint_6"]',
            "teleop.joint_names（list[str] | None）",
            lambda c: len(c.teleop.joint_names) == 6,
        ),
        ("--robot.feedback_sign=[-1,1,1,-1,1,-1]", "feedback_sign（list[float]）", lambda c: c.robot.feedback_sign[0] == -1),
        ("--robot.mapping_mode=affine", "mapping_mode", lambda c: c.robot.mapping_mode == "affine"),
        ("--robot.mapping_file=./x.json", "mapping_file", lambda c: c.robot.mapping_file == "./x.json"),
        ("--robot.control_state=1", "control_state", lambda c: c.robot.control_state == 1),
        ("--robot.pc_ctrl_process_state=2", "pc_ctrl_process_state", lambda c: c.robot.pc_ctrl_process_state == 2),
        ("--robot.max_stale_s=0.5", "robot.max_stale_s", lambda c: abs(c.robot.max_stale_s - 0.5) < 1e-9),
        ("--teleop.max_stale_s=0.5", "teleop.max_stale_s", lambda c: abs(c.teleop.max_stale_s - 0.5) < 1e-9),
        ("--teleop.hold_last_on_stale=false", "teleop.hold_last_on_stale", lambda c: c.teleop.hold_last_on_stale is False),
        ("--teleop.enable_feedback=false", "teleop.enable_feedback", lambda c: c.teleop.enable_feedback is False),
        ("--teleop.auto_enable=true", "teleop.auto_enable", lambda c: c.teleop.auto_enable is True),
        ("--teleop.target_flag=1", "teleop.target_flag", lambda c: c.teleop.target_flag == 1),
    ]

    for arg, label, pred in cases:
        try:
            cfg = _parse(BASE + [arg])
            ok = bool(pred(cfg))
            check(label, ok, "" if ok else "断言不成立")
        except Exception as e:  # noqa: BLE001
            check(label, False, f"❌ {type(e).__name__}: {str(e)[:150]}")

    print()
    print("=" * 78)
    print("4) 错误参数必须被【拒绝】而不是静默忽略")
    print("=" * 78)
    for bad, label in (
        (["--robot.no_such_field=1"], "未知字段 --robot.no_such_field"),
        (["--telop.port=x"], "拼错的 --telop.port"),
        (["--robot.type=no_such_type"], "未注册的 --robot.type"),
    ):
        try:
            _parse(BASE + bad)
            check(label, False, "居然通过了（危险：拼错字段会被静默忽略）")
        except BaseException as e:  # noqa: BLE001
            check(label, True, type(e).__name__)

    print()
    print("=" * 78)
    print("5) 复刻 lerobot 的 load_plugin() —— 插件加载路径本身")
    print("=" * 78)
    # lerobot/configs/parser.py: load_plugin() 就是这两件事：
    #     package_module = importlib.import_module(plugin_path)
    #     for _f, pkg_name, _ispkg in pkgutil.iter_modules(package_module.__path__, name + "."):
    #         importlib.import_module(pkg_name)
    # 注意真实流程里 `lerobot` 早已导入，所以这里的顺序（先注册次、后加载插件）与之一致。
    import importlib
    import pkgutil

    try:
        pkg_mod = importlib.import_module("lerobot_arm_h723")
        subs = [n for _f, n, _ispkg in pkgutil.iter_modules(pkg_mod.__path__, pkg_mod.__name__ + ".")]
        for n in subs:
            importlib.import_module(n)
        check("load_plugin 等价的加载路径成功", True, f"子模块={subs}")
        check(
            "加载之后注册仍然在",
            RobotConfig.get_choice_name(pkg.ArmH723FollowerConfig) == "arm_h723_follower"
            and TeleoperatorConfig.get_choice_name(pkg.ArmH723LeaderConfig) == "arm_h723_leader",
        )
    except Exception as e:  # noqa: BLE001
        check(f"load_plugin 等价路径（{type(e).__name__}: {e}）", False)

    print()
    print("=" * 78)
    print("6) `discover_packages_path` 约定（约定模拟，不是跑真 lerobot）")
    print("=" * 78)
    # lerobot/configs/parser.py: PLUGIN_DISCOVERY_SUFFIX = "discover_packages_path"
    #   ① parse_plugin_args(): 扫所有 `--k=v`，**k 里含该子串**就收下 ⇒ `robot.discover_packages_path` 命中
    #   ② load_plugin(值)            ⇒ 见上面第 5 节
    #   ③ filter_arg(那个 k)          ⇒ 把它从 cli_args 里删掉，draccus 才看不到
    plugin_key = "robot.discover_packages_path"
    with_plugin = BASE + ["--robot.discover_packages_path=lerobot_arm_h723"]

    # ③ 之前：draccus 会硬报错（第 4 节已证明"未知参数一律拒绝"）——说明过滤是必需的
    try:
        _parse(with_plugin)
        check("未过滤时 draccus 会报错（证明过滤必需）", False, "居然通过了")
    except BaseException as e:  # noqa: BLE001
        check("未过滤时 draccus 会报错（证明过滤必需）", True, type(e).__name__)

    # 模拟 filter_arg 的语义：把以 `--<key>` 开头的参数整条删掉
    def filter_arg(key: str, args: list[str]) -> list[str]:
        out, i, opt = [], 0, f"--{key}"
        while i < len(args):
            a = args[i]
            if a == opt:
                i += 2
                continue
            if a.startswith(opt + "="):
                i += 1
                continue
            out.append(a)
            i += 1
        return out

    filtered = filter_arg(plugin_key, with_plugin)
    check("filter_arg 语义能摘掉该参数", all("discover_packages_path" not in a for a in filtered))
    try:
        cfg = _parse(filtered)
        check("过滤后与原命令等价解析", cfg.robot.type == "arm_h723_follower" and cfg.teleop.type == "arm_h723_leader")
    except BaseException as e:  # noqa: BLE001
        check(f"过滤后解析（{type(e).__name__}: {e}）", False)

    print()
    if FAILED:
        print(f"❌ {len(FAILED)} 项失败：")
        for f in FAILED:
            print("   -", f)
        print()
        print("排查提示：若是 '嵌套 dict' 那几项失败 → 说明该 lerobot 的 draccus 版本")
        print("          不支持 dict[str, list[float]]，把对应字段改成 str（收 JSON）即可。")
        return 1
    print("✅ 真实 draccus 能完整解析两个 Config —— CLI 这条路通，可以上 Ubuntu 了")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
