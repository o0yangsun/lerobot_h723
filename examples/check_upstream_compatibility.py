"""Hardware-free smoke check against an actual installed LeRobot, not stubs."""
from importlib.metadata import version
from lerobot.robots.config import RobotConfig
from lerobot.teleoperators.config import TeleoperatorConfig
import lerobot_arm_h723 as plugin

def main():
    print("LeRobot:", version("lerobot"))
    assert plugin.ArmH723Follower is not None
    assert plugin.ArmH723Leader is not None
    assert RobotConfig.get_choice_class("arm_h723_follower") is plugin.ArmH723FollowerConfig
    assert TeleoperatorConfig.get_choice_class("arm_h723_leader") is plugin.ArmH723LeaderConfig
    print("Explicit import and configuration registration passed; CLI discovery and hardware not tested.")

if __name__ == "__main__":
    main()
