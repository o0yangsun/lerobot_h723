"""离线验证：主臂夹爪通道（弧度 → 0/1）的换算是否正确。

不碰硬件、不需要装 lerobot —— 用仓库里 examples/_fake_lerobot.py 的假脚手架。
"""
from __future__ import annotations

import struct
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT / "examples"))
sys.path.insert(0, str(ROOT / "src"))

from _fake_lerobot import stage_fake_lerobot  # noqa: E402

stage_fake_lerobot()

from lerobot_arm_h723.arm_h723_leader import ArmH723Leader, ArmH723LeaderConfig  # noqa: E402
from lerobot_arm_h723.joints import DEFAULT_LEADER_NAMES, GRIPPER_NAME  # noqa: E402

FAIL: list[str] = []
N = 0


def ck(label: str, cond: bool, extra: str = "") -> None:
    global N
    N += 1
    print(("  ✅ " if cond else "  ❌ ") + label + (("   " + extra) if extra else ""))
    if not cond:
        FAIL.append(label)


class FakeLink:
    """只实现 get_action 需要的那部分接口。"""

    is_open = True

    def __init__(self, payload: bytes) -> None:
        self.payload = payload
        self.tx: list[bytes] = []

    def latest(self, nid):  # noqa: ANN001
        return (time.perf_counter(), self.payload)

    def rx_hz(self, nid):  # noqa: ANN001
        return 55.0

    def send(self, frame: bytes) -> None:
        self.tx.append(frame)


def uplink(*rads: float, locked: int = 1) -> bytes:
    """构造 0x60 的【数据段】：N×int32(rad×10000) + 1 字节使能。"""
    return struct.pack(f"<{len(rads)}i", *(int(round(r * 10000)) for r in rads)) + bytes([locked])


def make(thr, names=None):  # noqa: ANN001
    cfg = ArmH723LeaderConfig(port="FAKE_LEADER", gripper_threshold_rad=thr, joint_names=names)
    return ArmH723Leader(cfg)


print("【1】默认关节名（应为 7 路，末位是 gripper）")
ck("DEFAULT_LEADER_NAMES 长度 == 7", len(DEFAULT_LEADER_NAMES) == 7, str(DEFAULT_LEADER_NAMES))
ck("末位是 gripper", DEFAULT_LEADER_NAMES[-1] == GRIPPER_NAME)

print("\n【2】7 路帧 + 阈值 0.5 ⇒ 夹爪按区间输出 0/1")
G = 0.5
for rad, want, tag in [(0.10, 0.0, "小于阈值"), (0.50, 0.0, "正好等于阈值(取不开)"),
                       (0.60, 1.0, "大于阈值"), (-0.30, 0.0, "负值")]:
    ld = make(G)
    ld._gripper_idx = 6
    six = [0.1] * 6
    ld.link = FakeLink(uplink(*six, rad))
    a = ld.get_action()
    ck(f"gripper_rad={rad:+.2f} （{tag}）⇒ {want}", a["gripper.pos"] == want,
       f"实得 {a['gripper.pos']}")

print("\n【3】6 路帧（未烧 7 路固件）+ 阈值 ⇒ 夹爪缺通道时输出 0.0，不报错")
ld = make(G)
ld.link = FakeLink(uplink(*([0.2] * 6)))
a = ld.get_action()
ck("仍返回 7 个键", len(a) == 7, str(len(a)))
ck("gripper.pos == 0.0", a["gripper.pos"] == 0.0, f"实得 {a['gripper.pos']}")
ck("其余 6 路读数正确", abs(a["joint_1.pos"] - 0.2) < 1e-6)

print("\n【4】threshold=None ⇒ 透传弧度（并打一次 WARNING）")
ld = make(None)
ld.link = FakeLink(uplink(*([0.0] * 6), 0.77))
a = ld.get_action()
ck("gripper.pos == 0.77（原始弧度）", abs(a["gripper.pos"] - 0.77) < 1e-6,
   f"实得 {a['gripper.pos']}")

print("\n【5】send_feedback：夹爪通道填【主臂实测角】，不是 action 空间的 0/1")
ld = make(G)
ld.link = FakeLink(uplink(*([0.0] * 6), 0.30))
ld.get_action()
ld.send_feedback({f"joint_{i}.pos": 0.05 for i in range(1, 7)} | {"gripper.pos": 1.0})
sent = ld.link.tx[-1]
dlen = sent[3]
ck("0x61 数据段长度 == 29（7×4+1）", dlen == 29, f"实得 {dlen}")
vals = struct.unpack("<7i", sent[4:32])
ck("前 6 路 = 0.05 rad 的目标", all(abs(v - 500) <= 1 for v in vals[:6]), str(vals[:6]))
# ★ 判据更新（2026-10-02）：夹爪第 7 路必须填**实测弧度**。
#   曾经写成 `_last_action["gripper.pos"]`（= 传进来的 1.0），
#   那会被固件当成**目标角 1.0 rad**（= 57.3°）去驱动主臂夹爪 —— 是 bug。
#   正确语义是"目标 = 当前位置"，等价于不动它（与固件 0x63 HOLD 同思路）。
ck("第 7 路 = 实测 0.30 rad（不是 0/1 的 1.0 rad）", abs(vals[6] - 3000) <= 2,
   f"实得 {vals[6]}（期望 3000）")

print("\n【6】gripper_invert=True ⇒ 开合对调")
for rad, want in [(0.10, 1.0), (0.90, 0.0)]:
    cfg = ArmH723LeaderConfig(port="FAKE_LEADER", gripper_threshold_rad=G,
                              gripper_invert=True)
    ld = ArmH723Leader(cfg)
    ld.link = FakeLink(uplink(*([0.0] * 6), rad))
    a = ld.get_action()
    ck(f"invert: gripper_rad={rad:+.2f} ⇒ {want}", a["gripper.pos"] == want,
       f"实得 {a['gripper.pos']}")

print("\n【7】配置字段可被 CLI 识别（draccus 用）")
for f in ("gripper_threshold_rad", "gripper_invert"):
    ck(f"ArmH723LeaderConfig 有 {f}", f in ArmH723LeaderConfig.__dataclass_fields__)

print("\n" + "=" * 60)
if FAIL:
    print(f"❌ {len(FAIL)}/{N} 项未通过：")
    for f in FAIL:
        print("   -", f)
    sys.exit(1)
print(f"✅ 全部 {N} 项通过")
