"""双臂回巢 `ArmH723Follower.home_with_leader()` —— 离线自测（**不碰真硬件**）。

━━━ 为什么必须离线先测 ━━━
这个方法会在**每条 episode 结束后真的驱动主臂与从臂**。它的几条承诺都是可量化的，
但在真臂上没法测（一跑就动，"每帧增量/卡住判定"根本量不到）：

  T1 **能到位**：主臂按 12°/s 斜坡走到巢位，从臂逐帧跟随、跟差 ≤ 5°
  T2 **卡住检测**：目标在推进、主臂实测不动超过 stall_s ⇒ 中止（reason=stalled）
  T3 **等失能超时**：PA15 一直不按 ⇒ reason=unlock_timeout（调用方据此停录）
  T4 **末条不等**：wait_unlock=False ⇒ 回完立刻返回
  T5 **没巢位**：主臂连接时没读到姿态 ⇒ reason=no_nest，一帧不发
  T6 **软启动**：前 3° 的目标推进速率 ≈ 6°/s，之后才是 12°/s

★ 只桩串口 `link`，**不桩 `send_action`** ⇒ 软限位/相对限幅/0x21 组帧全部真实执行。

用法：
    python examples/selftest_home_dual.py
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

stage_fake_lerobot()

from lerobot_arm_h723.arm_h723_follower import (  # noqa: E402
    ArmH723Follower,
    ArmH723FollowerConfig,
)
from lerobot_arm_h723.frame import (  # noqa: E402
    ID_FOLLOWER_TARGET,
    ID_LEADER_ENABLE,
    ID_LEADER_HOLD,
    ID_LEADER_TARGET,
    ID_LEADER_UP,
    LEADER_LIMIT_DEG,
    build_frame,
)
from lerobot_arm_h723.joints import FOLLOWER_WIRE_JOINTS, pos_key  # noqa: E402

N = 0
FAIL: list[str] = []


def ck(label: str, cond: bool, extra: str = "") -> None:
    global N
    N += 1
    print("  %s %s%s" % ("✅" if cond else "❌", label, ("   " + extra) if extra else ""))
    if not cond:
        FAIL.append(label)


# ---------------------------------------------------------------- 假从臂
class FollowerPlant:
    """朝"最后下发的目标"按 max_rate 走（时间无关：每次 poll 走固定 2°）。"""

    def __init__(self, start_deg: list[float]) -> None:
        self.pos = [math.radians(v) for v in start_deg]

    def step(self, cmd_rad: list[float]) -> None:
        cap = math.radians(2.0)
        for i in range(FOLLOWER_WIRE_JOINTS):
            d = cmd_rad[i] - self.pos[i]
            self.pos[i] += max(-cap, min(cap, d))


class FollowerLink:
    def __init__(self) -> None:
        self.sent: list[bytes] = []
        self.is_open = True

    def send(self, frame: bytes) -> None:
        self.sent.append(bytes(frame))

    def latest_age_s(self, _id: int) -> float:
        return 0.01

    def last_targets_rad(self) -> list[float]:
        fr = self.sent[-1]
        assert fr[2] == ID_FOLLOWER_TARGET and fr[3] == 27, "0x21 帧格式不对"
        return [v / 10000.0 for v in struct.unpack_from("<6i", fr, 4)]


def mk_robot(plant: FollowerPlant, link: FollowerLink) -> ArmH723Follower:
    cfg = ArmH723FollowerConfig(port="FAKE", use_gripper=True,
                               gripper_control="torque", gripper_obs_source="real")
    r = ArmH723Follower(cfg)
    r.link = link
    r._has_obs = True
    r._last_obs_pos_rad = list(plant.pos)
    r._last_cmd_rad = list(plant.pos)
    r._last_cmd_gripper = 0

    def _obs():
        # 只同步观测，不推进被控对象 —— 推进放在 send_action 上（见下），
        # 这样才是"每发一帧、机械走一点"的真实节奏。
        r._last_obs_pos_rad = list(plant.pos)
        return {}

    r.get_observation = _obs       # 只桩观测；send_action 保持真身
    _real_send = r.send_action

    def _send(action):
        out = _real_send(action)   # 真身：软限位/限幅/组帧全部执行
        plant.step(r._last_cmd_rad)
        return out

    r.send_action = _send
    return r


# ---------------------------------------------------------------- 假主臂
class LeaderLink:
    """0x61 → 让假主臂以 12°/s 朝目标走；0x60 → 回读当前位置。"""

    def __init__(self, leader: "FakeLeader") -> None:
        self.leader = leader
        self.is_open = True
        self.tx: list[bytes] = []

    def send(self, frame: bytes) -> None:
        self.tx.append(bytes(frame))
        if frame[2] == ID_LEADER_ENABLE:
            self.leader.locked = 1
        elif frame[2] == ID_LEADER_HOLD:
            pass
        elif frame[2] == ID_LEADER_TARGET:
            n = (frame[3] - 1) // 4
            tgt = [v / 10000.0 * 180.0 / math.pi
                   for v in struct.unpack_from("<%di" % n, frame, 4)]
            self.leader.sent_targets.append(tgt[:FOLLOWER_WIRE_JOINTS])
            if self.leader.blocked:
                return
            step = 12.0 * 0.06          # 12°/s × 60 ms
            for i in range(FOLLOWER_WIRE_JOINTS):
                d = tgt[i] - self.leader.pos[i]
                self.leader.pos[i] += max(-step, min(step, d))

    def latest(self, nid: int):
        if nid != ID_LEADER_UP:
            return None
        vals = [int(math.radians(v) * 10000) for v in self.leader.pos]
        payload = struct.pack("<%di" % len(vals), *vals) + bytes([self.leader.locked])
        return time.perf_counter(), payload

    def latest_age_s(self, _id: int) -> float:
        return 0.01


class FakeLeader:
    def __init__(self, start_deg: list[float], nest_deg: list[float] | None,
                 locked: int = 1, blocked: bool = False) -> None:
        self.pos = [float(v) for v in start_deg] + [0.0]
        self.home_nest_deg = list(nest_deg) if nest_deg is not None else None
        self.locked = locked
        self.blocked = blocked
        self.sent_targets: list[list[float]] = []
        self.link = LeaderLink(self)

    def get_action(self) -> dict:
        act = {pos_key("joint_%d" % (i + 1)): math.radians(self.pos[i])
               for i in range(FOLLOWER_WIRE_JOINTS)}
        act["gripper.pos"] = 0.0
        return act


START = [-20.0, -30.0, 25.0, 5.0, -10.0, 8.0]
NEST = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]

print("=" * 96)
print("  双臂回巢 home_with_leader() 离线自测")
print("=" * 96)

# ------------------------------------------------------------------ T1
print("\n【T1】正常回巢：主臂 12°/s 走到巢位，从臂逐帧跟随")
plant, flink = FollowerPlant(START), FollowerLink()
robot = mk_robot(plant, flink)
leader = FakeLeader(START, NEST, locked=1)
res = robot.home_with_leader(leader, wait_unlock=False, timeout_s=20.0, rounds=2,
                             settle_s=0.05, verbose=False)
# ★ 期望终点必须用【钳位后】的巢位：主臂 J3 的软限位下限是 +3°，
#   巢位给 0 会被钳成 +3 —— 拿未钳位的 0 去比会一直差 3°（这是测试期望写错，不是算法错）。
NEST_GOAL = [min(LEADER_LIMIT_DEG[i][1], max(LEADER_LIMIT_DEG[i][0], NEST[i]))
             for i in range(FOLLOWER_WIRE_JOINTS)]

worst = max(abs(leader.pos[i] - NEST_GOAL[i]) for i in range(FOLLOWER_WIRE_JOINTS))
ck("返回 ok", bool(res.get("ok")), "reason=%s" % res.get("reason"))
ck("主臂到位（相对钳位后巢位，残差 ≤2°）", worst <= 2.0, "%.2f°" % worst)
_fel = res.get("follow_err_deg")
ck("从臂跟差 ≤5°", (_fel is not None and _fel <= 5.0), "%s°" % _fel)
ck("0x61 载荷是 7 路（len = 4+29+2 = 35）",
   all(len(f) == 35 for f in leader.link.tx if f[2] == ID_LEADER_TARGET),
   "%d 帧" % len([f for f in leader.link.tx if f[2] == ID_LEADER_TARGET]))
ck("从臂收到 0x21 帧", len(flink.sent) > 10, "%d 帧" % len(flink.sent))

# ------------------------------------------------------------------ T6
print("\n【T6】软启动：前 3° 目标推进 ≈6°/s，之后 12°/s")
tgs = leader.sent_targets
if len(tgs) > 5:
    d1 = abs(tgs[0][2] - START[2])                     # 第一个目标点相对起点
    d5 = abs(tgs[min(5, len(tgs) - 1)][2] - tgs[0][2])  # 前 5 帧的推进
    ck("首帧增量很小（软启动，<0.4°）", d1 < 0.4, "%.3f°" % d1)
    ck("前 5 帧平均增量 <0.5°/帧（≈6°/s×0.06s=0.36）", d5 / 5 < 0.5,
       "%.3f°/帧" % (d5 / 5))
else:
    ck("软启动（样本不足）", False, "只有 %d 帧" % len(tgs))

# ------------------------------------------------------------------ T2
print("\n【T2】卡住检测：目标在推进、主臂实测不动 ⇒ 中止")
plant2, flink2 = FollowerPlant(START), FollowerLink()
robot2 = mk_robot(plant2, flink2)
leader2 = FakeLeader(START, NEST, locked=1, blocked=True)
res2 = robot2.home_with_leader(leader2, wait_unlock=False, timeout_s=10.0,
                               stall_s=0.3, settle_s=0.05, verbose=False)
ck("reason=stalled", res2.get("reason") == "stalled", "reason=%s" % res2.get("reason"))
ck("未误报 ok", not res2.get("ok"))

# ------------------------------------------------------------------ T3
print("\n【T3】等 PA15 超时 ⇒ unlock_timeout")
plant3, flink3 = FollowerPlant(START), FollowerLink()
robot3 = mk_robot(plant3, flink3)
leader3 = FakeLeader(START, NEST, locked=1)
res3 = robot3.home_with_leader(leader3, wait_unlock=True, unlock_timeout_s=0.6,
                               timeout_s=20.0, rounds=1, settle_s=0.05, verbose=False)
ck("reason=unlock_timeout", res3.get("reason") == "unlock_timeout",
   "reason=%s" % res3.get("reason"))

# ------------------------------------------------------------------ T4
print("\n【T4】末条不等失能：wait_unlock=False ⇒ 很快返回")
plant4, flink4 = FollowerPlant(START), FollowerLink()
robot4 = mk_robot(plant4, flink4)
leader4 = FakeLeader(START, NEST, locked=1)
t0 = time.perf_counter()
robot4.home_with_leader(leader4, wait_unlock=False, timeout_s=20.0, rounds=1,
                        settle_s=0.05, verbose=False)
el = time.perf_counter() - t0
ck("耗时 <3s（没有傻等 120s）", el < 3.0, "%.2fs" % el)

# ------------------------------------------------------------------ T5
print("\n【T5】没有巢位 ⇒ no_nest，且一帧都不发")
plant5, flink5 = FollowerPlant(START), FollowerLink()
robot5 = mk_robot(plant5, flink5)
leader5 = FakeLeader(START, None, locked=0)
res5 = robot5.home_with_leader(leader5, wait_unlock=False, verbose=False)
ck("reason=no_nest", res5.get("reason") == "no_nest", "reason=%s" % res5.get("reason"))
ck("没发 0x61", not any(f[2] == ID_LEADER_TARGET for f in leader5.link.tx))

# ---------------------------------------------------------------- T6 固定巢位
print("\n【T6】固定巢位（nest_deg_csv 覆盖「连接时捕获」）")
from lerobot_arm_h723.arm_h723_leader import (  # noqa: E402
    ArmH723Leader,
    ArmH723LeaderConfig,
)

_ldr = ArmH723Leader(ArmH723LeaderConfig(port="/dev/null",
                                         nest_deg_csv="1.5,-30.25,40,0,-15.5,2"))
_nest = _ldr.capture_nest(wait_s=0.1, verbose=False)
ck("配了 nest_deg_csv ⇒ 不读连接姿态、直接用文件值",
   _nest == [1.5, -30.25, 40.0, 0.0, -15.5, 2.0], str(_nest))
ck("固定巢位通过可信度检查（落进软限位）", bool(getattr(_ldr, "nest_ok", False)),
   "nest_ok=%s" % getattr(_ldr, "nest_ok", None))

_ldr2 = ArmH723Leader(ArmH723LeaderConfig(port="/dev/null", nest_deg_csv="坏数据"))
try:
    _ldr2.capture_nest(wait_s=0.1, verbose=False)
    ck("nest_deg_csv 非法时不抛异常（退回旧路径）", True)
except Exception as e:  # noqa: BLE001
    ck("nest_deg_csv 非法时不抛异常（退回旧路径）", False, repr(e))

print("\n" + "=" * 96)
if FAIL:
    print("❌ %d/%d 项失败：%s" % (len(FAIL), N, "；".join(FAIL)))
    sys.exit(1)
print("✅ 全部 %d 项通过" % N)
print("=" * 96)
