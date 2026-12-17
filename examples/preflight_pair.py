"""Parse the actual LeRobot teleoperate config and check H723 pairing.

This command ONLY validates configuration. It never calls connect(),
teleoperate(), send_action(), or any motor/serial interface.
Pass the same options as lerobot-teleoperate.
"""
from lerobot.configs import parser
from lerobot.scripts.lerobot_teleoperate import TeleoperateConfig
import lerobot_arm_h723 as plugin


@parser.wrap()
def preflight(cfg: TeleoperateConfig):
    if not isinstance(cfg.robot, plugin.ArmH723FollowerConfig) or not isinstance(cfg.teleop, plugin.ArmH723LeaderConfig):
        raise ValueError("Preflight requires the H723 follower and leader")
    robot = plugin.ArmH723Follower(cfg.robot)
    teleop = plugin.ArmH723Leader(cfg.teleop)
    plugin.check_key_alignment(robot, teleop, strict=True)
    if robot.has_gripper and cfg.teleop.gripper_control == "binary" and cfg.teleop.gripper_threshold_rad is None:
        raise ValueError("Binary gripper requires an explicitly calibrated leader threshold")
    print("H723 pair preflight passed (no hardware opened)")


if __name__ == "__main__":
    preflight()
