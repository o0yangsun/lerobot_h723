"""Offline tests for legacy tool entry guards and the current signed wire contract.

No device access: subprocesses get a serial stub that raises on open.
The firmware receive behavior is independently tested in the vehicle host CI.
"""
import os
from pathlib import Path
import struct
import subprocess
import sys
import tempfile

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "src"))
from lerobot_arm_h723 import frame as f

# Exercise the real encoder, not a replacement parser. All values below are
# test fixtures, never a suggested physical gripper setting or cleanup pose.
for mode, expected in [(f.GRIPPER_OPEN, 40), (f.GRIPPER_CLOSE, -40)]:
    assert f.gripper_mode_to_wire(mode, 40) == expected
for effort in (-100, -40, 0, 40, 100):
    payload = f.encode_follower_target([0.1,-0.2,0.3,-0.4,0.5,-0.6],
                                       gripper=effort, control_state=1, process_state=0)
    assert len(payload) == 27
    assert struct.unpack("<6i", payload[:24]) == (1000,-2000,3000,-4000,5000,-6000)
    assert struct.unpack("b", payload[24:25])[0] == effort
    assert payload[25:] == bytes([1,0])
    wire = f.build_frame(f.ID_FOLLOWER_TARGET, payload)
    assert f.FrameParser().feed(wire) == [(f.ID_FOLLOWER_TARGET, payload)]
    for idx in (1, -2, -1):
        bad = bytearray(wire)
        bad[idx] ^= 1
        assert f.FrameParser().feed(bad) == []
    assert f.FrameParser().feed(wire[:-1]) == []
print("5 signed effort fixtures and corrupt/truncated frame checks passed")

cases = [
    ("selftest_follower_hil.py", ["--port", "NO_DEVICE"]),
    ("selftest_follower_hil.py", ["--port", "NO_DEVICE", "--octo", "--force"]),
    *[(name, ["--port","NO_DEVICE", *flags])
      for name in ("verify_stop_semantics.py","verify_frame_robustness.py","verify_joint_clamp.py")
      for flags in ([], ["--octo"], ["--octo","--yes"])],
    ("teleop_direct.py", ["--leader","NO_DEVICE","--follower","NO_DEVICE","--live"]),
]
with tempfile.TemporaryDirectory() as folder:
    # If a regression opens a serial device this cannot reach real hardware.
    Path(folder, "serial.py").write_text(
        "def Serial(*a, **k):\n    raise RuntimeError('UNEXPECTED_SERIAL_OPEN')\n",
        encoding="utf-8")
    env = dict(os.environ, PYTHONPATH=os.pathsep.join([folder, str(HERE.parent/"src")]))
    for name, args in cases:
        result = subprocess.run([sys.executable, str(HERE/name), *args],
                                capture_output=True, text=True, env=env, timeout=20)
        assert result.returncode == 2 and "REVIEW_BLOCKED:" in result.stderr, (name,args,result.stdout,result.stderr)
        assert "UNEXPECTED_SERIAL_OPEN" not in result.stderr, (name,args)
        print("blocked:", name, " ".join(args[2:]))
print(f"{len(cases)} legacy hardware entry checks passed without opening serial")


# Actual dry-run clamp helper, imported without opening either serial link.
import math
from teleop_direct import preview_clamp_rad, FOLLOWER_LIMIT_RAD, gripper_wire_from_rad
expected_limits = [(-2.4, 2.4), (-2.1, .05), (-.05, 2.65),
                   (-3.14, 3.14), (-.69813, .69813), (-1.57, 1.57)]
for index, (lo, hi) in enumerate(expected_limits):
    low, high = lo+math.radians(2), hi-math.radians(2)
    assert math.isclose(FOLLOWER_LIMIT_RAD[index][0],low)
    assert math.isclose(FOLLOWER_LIMIT_RAD[index][1],high)
    assert preview_clamp_rad(index,lo-1)==(low,True)
    assert preview_clamp_rad(index,hi+1)==(high,True)
    mid=(low+high)/2
    assert preview_clamp_rad(index,mid)==(mid,False)
    for invalid in (float("nan"), float("inf"), -float("inf")):
        try:
            preview_clamp_rad(index,invalid)
        except ValueError:
            pass
        else:
            raise AssertionError("nonfinite accepted")
assert abs(math.degrees(FOLLOWER_LIMIT_RAD[4][1])-38)<.001
for angle, effort in ((-1,-100),(0,0),(1,100)):
    assert gripper_wire_from_rad(angle,mode="torque",level=40,close_above=.5,
                                 sign=1,center_rad=0,deadband_rad=.1,
                                 full_scale_rad=.9)==effort
print("6 joint preview limit, nonfinite and torque mapping checks passed")
