"""Actual CLI discovery probe. Help only: never connect or execute a control loop."""
import subprocess
import shutil

cli=shutil.which("lerobot-teleoperate")
if cli is None:
    raise RuntimeError("Installed LeRobot has no lerobot-teleoperate entry point")
cmd=[cli,
     "--robot.discover_packages_path=lerobot_arm_h723",
     "--teleop.discover_packages_path=lerobot_arm_h723",
     "--robot.type=arm_h723_follower",
     "--teleop.type=arm_h723_leader",
     "--help"]
result=subprocess.run(cmd,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True,timeout=60)
print(result.stdout)
assert result.returncode==0, f"CLI help failed: {result.returncode}"
for option in ("--robot.gripper_control","--teleop.gripper_control"):
    assert option in result.stdout, f"Plugin-specific option missing: {option}"
print("Actual CLI help exposes both plugin gripper controls; no hardware connected.")

# Validate the same CLI configuration through the real upstream parser.
# The preflight is independent of the official motion command.
import sys
from pathlib import Path
preflight = Path(__file__).with_name("preflight_pair.py")
base = [sys.executable, str(preflight),
        "--robot.discover_packages_path=lerobot_arm_h723",
        "--teleop.discover_packages_path=lerobot_arm_h723",
        "--robot.type=arm_h723_follower", "--teleop.type=arm_h723_leader",
        "--robot.port=/dev/ci-no-robot", "--teleop.port=/dev/ci-no-teleop",
        "--robot.id=ci-follower", "--teleop.id=ci-leader",
        "--robot.use_gripper=true", "--robot.gripper_control=torque"]
good = subprocess.run(base+["--teleop.gripper_control=torque"], capture_output=True, text=True, timeout=60)
print(good.stdout, good.stderr)
assert good.returncode == 0 and "H723 pair preflight passed" in good.stdout
bad = subprocess.run(base+["--teleop.gripper_control=binary"], capture_output=True, text=True, timeout=60)
print(bad.stdout, bad.stderr)
assert bad.returncode != 0 and "Gripper action semantics mismatch" in bad.stderr
print("Real parser pair preflight accepted matching mode and rejected mismatch.")
