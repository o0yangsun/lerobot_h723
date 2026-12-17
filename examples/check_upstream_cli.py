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
