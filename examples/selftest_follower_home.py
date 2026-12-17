"""从臂「回巢」`ArmH723Follower.home()` —— 离线自测（**不碰真硬件**）。

━━━ 和 `selftest_home.py` 的区别 ━━━
`selftest_home.py` 测的是 **主臂** 的 `ArmH723Leader.home()`（0x61 闭环回零）；
本文件测 **从臂** 的 `ArmH723Follower.home()`（0x21 慢速多步回巢）。
两者机制不同（一个靠 0x62/0x61，一个靠 0x21 + 相对限幅），不能共用测试。

━━━ 为什么必须离线先测 ━━━
`home()` 会在**每条 episode 结束之后真的移动从臂**。它的三条承诺都是**可量化**的，
但在真臂上量不到（一跑就动，没法测"每帧增量"）：

  T3a **慢**：每帧下发的目标增量 ≤ `home_speed_deg_s / home_fps`（"多步、不猛"）
  T3b **准**：走完在容差内到位（对一阶限速的假被控对象闭环）
  T3c **不绕安全层**：★ 这里**只桩串口 `link`，不桩 `send_action`**
      ⇒ 软限位钳位、`max_relative_target` 限幅、0x21 组帧全部**真实执行**

另外还测：T1 未启用短路 / T2 没有巢位 / T4 越界巢位按钳位后判到位 / T5 超时兜底。

用法（本机 Windows 也能跑，无需 lerobot 真身）：
    python examples/selftest_follower_home.py
"""

from __future__ import annotations

import math
import struct
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src"))
sys.path.insert(0, str(Path(__file__).resolve().parent))

from _fake_lerobot import stage_fake_lerobot  # noqa: E402

stage_fake_lerobot()   # ★ 假 lerobot（临时目录，本进程内生效）

from lerobot_arm_h723.arm_h723_follower import (  # noqa: E402
    ArmH723Follower,
    ArmH723FollowerConfig,
)
from lerobot_arm_h723.frame import ID_FOLLOWER_TARGET  # noqa: E402
from lerobot_arm_h723.joints import FOLLOWER_WIRE_JOINTS  # noqa: E402

N = 0
FAIL: list[str] = []


def ck(label: str, cond: bool, extra: str = "") -> None:
    global N
    N += 1
    print("  %s %s%s" % ("✅" if cond else "❌", label, ("   " + extra) if extra else ""))
    if not cond:
        FAIL.append(label)


class FakeLink:
    """只拦串口传输。`send_action()` 本身照常跑（软限位/限幅/组帧都是真的）。"""

    def __init__(self, age_s: float = 0.01) -> None:
        self.sent: list[bytes] = []
        self.is_open = True
        self._age = age_s

    def send(self, frame: bytes) -> None:
        self.sent.append(bytes(frame))

    def latest_age_s(self, _id: int) -> float:
        return self._age

    def targets_rad(self) -> list[list[float]]:
        """把已下发的 0x21 解析回 6 路目标（弧度），并顺带校验帧格式。"""
        out = []
        for fr in self.sent:
            assert fr[0] == 0xFF and fr[2] == ID_FOLLOWER_TARGET, "帧头/ID 不对"
            assert fr[3] == 27, "0x21 的 dlen 必须是 27，实测 %d" % fr[3]
            out.append([v / 10000.0 for v in struct.unpack_from("<6i", fr, 4)])
        return out

    def last_gripper_byte(self) -> int:
        return struct.unpack_from("<b", self.sent[-1], 4 + 24)[0]


class Plant:
    """假从臂：朝"实际下发的目标"以不超过 max_rate 的速度靠近。

    ★ 必须按**真实流逝时间**积分 —— 真臂是"一直在动"，不是"只在被轮询的那一瞬才动"。
    第一版按"每次 get_observation 固定走 1/fps"写，结果每轮之间臂几乎不动，
    于是 `home()` 看起来"不收敛、目标来回跳" —— **那是假被控对象的错，不是 home() 的错**。
    """

    def __init__(self, start_deg: list[float], max_rate_deg_s: float = 34.0) -> None:
        self.pos = [math.radians(v) for v in start_deg]
        self.max_rate = math.radians(max_rate_deg_s)
        self.t = time.perf_counter()

    def step(self, cmd_rad: list[float]) -> None:
        now = time.perf_counter()
        dt = max(0.0, now - self.t)
        self.t = now
        cap = self.max_rate * dt
        for i in range(FOLLOWER_WIRE_JOINTS):
            d = cmd_rad[i] - self.pos[i]
            if abs(d) > cap:
                d = math.copysign(cap, d)
            self.pos[i] += d


def mk_robot(plant: Plant, link: FakeLink, **over) -> ArmH723Follower:
    cfg = ArmH723FollowerConfig(
        port="FAKE", use_gripper=True, gripper_control="torque",
        gripper_obs_source="real", **over,
    )
    r = ArmH723Follower(cfg)
    r.link = link
    r._has_obs = True
    r._last_obs_pos_rad = list(plant.pos)
    r._last_cmd_rad = list(plant.pos)
    r._last_cmd_gripper = 0

    def _obs():
        plant.step(r._last_cmd_rad)
        r._last_obs_pos_rad = list(plant.pos)
        return {}

    r.get_observation = _obs          # 只桩观测；send_action 保持真身
    return r


print("=" * 96)
print("  从臂 home()（回巢）离线自测")
print("=" * 96)

# ---------------------------------------------------------------- T1
print("\n【T1】未启用（home_on_episode_end=False）且 force=False ⇒ 短路、一帧不发")
plant, link = Plant([0, -20, 40, 0, 10, 0]), FakeLink()
r = mk_robot(plant, link, home_on_episode_end=False)
res = r.home()
ck("reason == 'disabled'", res["reason"] == "disabled", str(res["reason"]))
ck("一帧都没发", len(link.sent) == 0, "sent=%d" % len(link.sent))
plant2, link2 = Plant([0, -20, 40, 0, 10, 0]), FakeLink()
r2 = mk_robot(plant2, link2, home_on_episode_end=False,
              home_target_deg_csv="0,0,0,0,0,0", home_speed_deg_s=60.0, home_settle_s=0.05)
ck("force=True 能绕过开关（命令行手动回巢用）", r2.home(force=True)["reason"] != "disabled")

# ---------------------------------------------------------------- T2
print("\n【T2】没配 csv 也没捕获过巢位 ⇒ 'no_target'、一帧不发")
plant, link = Plant([0, -20, 40, 0, 10, 0]), FakeLink()
r = mk_robot(plant, link, home_on_episode_end=True)
res = r.home()
ck("reason == 'no_target'", res["reason"] == "no_target", str(res["reason"]))
ck("一帧都没发", len(link.sent) == 0, "sent=%d" % len(link.sent))

# ---------------------------------------------------------------- T3
print("\n【T3】正常回巢：0,-20,40,0,10,0 ⇒ 巢位 0,-30,30,0,0,0（60°/s @30fps ⇒ ≤2°/帧）")
start_deg = [0.0, -20.0, 40.0, 0.0, 10.0, 0.0]
nest_deg = [0.0, -30.0, 30.0, 0.0, 0.0, 0.0]
plant, link = Plant(start_deg), FakeLink()
r = mk_robot(plant, link, home_on_episode_end=True,
             home_target_deg_csv=",".join(str(v) for v in nest_deg),
             home_speed_deg_s=60.0, home_fps=30.0, home_settle_s=0.05)
t0 = time.perf_counter()
res = r.home()
el = time.perf_counter() - t0
ck("ok=True", res["ok"], "reason=%s 残差=%s°" % (res["reason"], res["worst_deg"]))

tg = link.targets_rad()
ck("确实分多步下发（> 5 帧）", len(tg) > 5, "%d 帧" % len(tg))
step_cap = math.radians(60.0 / 30.0)
worst_step = 0.0
for a, b in zip(tg, tg[1:]):
    worst_step = max(worst_step, max(abs(b[i] - a[i]) for i in range(FOLLOWER_WIRE_JOINTS)))
ck("★ 每帧目标增量 ≤ home_speed/fps（2.00°）",
   worst_step <= step_cap + 1e-6, "实测最大 %.3f°" % math.degrees(worst_step))
ck("★ 对比：一步下发的话首帧增量最大会是 %.1f°"
   % max(abs(nest_deg[i] - start_deg[i]) for i in range(6)),
   worst_step < math.radians(5.0))
mono = True
worst_back = 0.0
for i in range(FOLLOWER_WIRE_JOINTS):
    seq = [f[i] for f in tg]
    tgt = math.radians(nest_deg[i])
    d0 = tgt - seq[0]
    if abs(d0) < 1e-9:
        continue
    sgn = 1.0 if d0 > 0 else -1.0
    prog = 0.0
    for v in seq:
        p = (v - seq[0]) * sgn
        worst_back = max(worst_back, prog - p)     # 相对已到达的最远处往回退了多少
        prog = max(prog, p)
# ⚠️ 断言要**容许小幅回调**：补偿量会在"冲过一点点"时把它拉回来（实测 0.87°），
#    那是正常的闭环修正，不是"来回摆"。真正要禁止的是"大幅回跳"
#    —— 第一版 home() 有过 7.09° 的回跳，这里以【一个步长】为界就足以抓住。
ck("★ 目标序列不来回摆（最大回退 ≤ 一个步长 2.00°）",
   worst_back <= step_cap + 1e-6, "实测最大回退 %.3f°" % math.degrees(worst_back))
for i, nm in enumerate(["J1", "J2", "J3", "J4", "J5", "J6"]):
    print("      %s 实到 %+7.2f°   巢位 %+7.2f°" % (nm, res["final_deg"][i], nest_deg[i]))
ck("到位残差 ≤ 容差 2.0°", res["worst_deg"] <= 2.0 + 1e-9, "%s°" % res["worst_deg"])
ck("耗时 < 5s", el < 5.0, "%.2fs" % el)
ck("★ 真的走 send_action：0x21 帧长都是 33",
   all(len(f) == 33 for f in link.sent), "帧长 %s" % sorted({len(f) for f in link.sent}))
ck("★ home_gripper='hold' ⇒ 夹爪沿用上次线上值（这里 0）",
   link.last_gripper_byte() == 0, "byte=%d" % link.last_gripper_byte())

# ---------------------------------------------------------------- T4
print("\n【T4】巢位越出软限位 ⇒ 告警 + 按【钳位后】的位置判到位")
print("     （速度取 30°/s < 从臂能力 34°/s —— 真机也该这么配，否则根本追不上）")
plant, link = Plant([0, -20, 0, 0, 0, 0]), FakeLink()
r = mk_robot(plant, link, home_on_episode_end=True,
             home_target_deg_csv="0,-80,0,0,0,0",          # J2 要 −80°，限位只到 −60°
             joint_soft_limits_deg={"joint_2": [-60.0, -10.0]},
             home_speed_deg_s=30.0, home_rounds=4, home_settle_s=0.05)
res = r.home()
ck("报了被钳位的路", any("joint_2" in c for c in res["clamped"]), str(res["clamped"]))
ck("目标按钳位后的 −60° 记账",
   abs(res["target_deg"][1] - (-60.0)) < 0.01, "target J2=%s°" % res["target_deg"][1])
ck("ok=True（判据用可达点，不拿够不到的原值判失败）", res["ok"], "reason=%s" % res["reason"])
ck("J2 实到贴近 −60°", abs(res["final_deg"][1] - (-60.0)) <= 2.1, "实到 %s°" % res["final_deg"][1])

# ---------------------------------------------------------------- T5
print("\n【T5】超时兜底：极小 timeout ⇒ reason='timeout' 且已停下")
plant, link = Plant([0, 0, 0, 0, 0, 0]), FakeLink()
r = mk_robot(plant, link, home_on_episode_end=True,
             home_target_deg_csv="0,-60,60,0,0,0",
             home_speed_deg_s=1.0, home_timeout_s=1.0, home_settle_s=0.05)
res = r.home()
ck("reason == 'timeout'", res["reason"] == "timeout", str(res["reason"]))
ck("超时前确实动过（发了帧）", len(link.sent) > 0, "%d 帧" % len(link.sent))

# ---------------------------------------------------------------- T6 配置校验
print("\n【T6】配置校验 fail-fast（校验在 【机器人 __init__】里，不在 config 上）")
for bad, why in (
    ({"home_gripper": "wrong"}, "home_gripper 拼错"),
    ({"home_speed_deg_s": 0.0}, "速度 0"),
    ({"home_speed_deg_s": 999.0}, "速度超上限"),
    ({"home_target_deg_csv": "1,2,3"}, "巢位只给了 3 个数"),
    ({"home_fps": 0.0}, "fps 为 0"),
):
    try:
        ArmH723Follower(ArmH723FollowerConfig(port="FAKE", **bad))
        ck("%s ⇒ 抛 ValueError" % why, False, "居然没抛")
    except ValueError:
        ck("%s ⇒ ValueError" % why, True)

print()
print("=" * 96)
if FAIL:
    print("❌ %d/%d 项失败：" % (len(FAIL), N))
    for x in FAIL:
        print("   -", x)
    sys.exit(1)
print("✅ 全部 %d 项通过" % N)
print("=" * 96)
