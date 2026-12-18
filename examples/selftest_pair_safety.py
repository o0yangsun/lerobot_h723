"""Offline checks for paired gripper semantics; no serial or motion."""
from types import SimpleNamespace as NS
from _fake_lerobot import stage_fake_lerobot
stage_fake_lerobot()
from lerobot_arm_h723 import check_key_alignment
from lerobot_arm_h723.arm_h723_follower import ArmH723Follower

def device(mode):
    return NS(action_features={"gripper.pos": float}, config=NS(gripper_control=mode))

for mode in ("binary", "torque"):
    assert check_key_alignment(device(mode), device(mode)) == ([], [])
for a, b in (("binary", "torque"), ("torque", "binary")):
    try:
        check_key_alignment(device(a), device(b))
    except ValueError:
        pass
    else:
        raise AssertionError("mismatched modes accepted")
for mode, policy, cmd, expected in (
    ("binary", "open", -40, 0.0),
    ("binary", "close", 40, 1.0),
    ("binary", "hold", -40, 1.0),
    ("binary", "hold", 40, 0.0),
    ("torque", "open", -40, 1.0),
    ("torque", "close", 40, -1.0),
    ("torque", "hold", -40, -0.4),
    ("torque", "free", 40, None),
):
    obj = NS(config=NS(gripper_control=mode, home_gripper=policy), _last_cmd_gripper=cmd)
    assert ArmH723Follower._home_gripper_value(obj) == expected
print("Paired gripper semantics checks passed")
