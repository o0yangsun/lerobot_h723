"""Offline regression of actual action entry and configuration validation."""
import struct
import time
import tempfile
import json
from pathlib import Path
from _fake_lerobot import stage_fake_lerobot
stage_fake_lerobot()
from lerobot_arm_h723 import frame as F
from lerobot_arm_h723.arm_h723_follower import ArmH723Follower, ArmH723FollowerConfig
from lerobot_arm_h723.arm_h723_leader import ArmH723Leader, ArmH723LeaderConfig
from lerobot.utils.errors import DeviceNotConnectedError

names=[f"joint_{i}" for i in range(1,7)]
action={n+".pos":0.2 for n in names}
payload=struct.pack("<12i",*([100]*6+[0]*6))+bytes([0,1,0])
class Link:
    is_open=True
    def __init__(self,p=payload):
        self.p=p
        self.written=[]
    def latest(self,nid): return time.perf_counter(),self.p
    def send(self,frame): self.written.append(frame)
    def close(self): self.is_open=False

errors=[]
passed=0
def rejects(label,fn,link=None):
    global passed
    before=list(link.written) if link else []
    try: fn()
    except (ValueError,DeviceNotConnectedError): 
        if link and link.written!=before: errors.append(label+": wrote frame")
        else: passed+=1
    else: errors.append(label+": accepted")

for mode in ("binary","torque"):
    robot=ArmH723Follower(ArmH723FollowerConfig(port="NONE",use_gripper=True,gripper_control=mode))
    link=Link(); robot.link=link; robot.get_observation()
    good={**action,"gripper.pos":0.8 if mode=="binary" else -0.4}
    robot.send_action(good)
    before=(list(robot._last_cmd_rad),robot._last_cmd_gripper)
    for k in good:
        for v in (float("nan"),float("inf"),-float("inf"),True,"0.2"):
            rejects(mode+" "+k+" "+str(v),lambda:robot.send_action({**good,k:v}),link)
        bad=dict(good); del bad[k]
        rejects(mode+" missing "+k,lambda:robot.send_action(bad),link)
    for v in (-2,2):
        rejects(mode+" grip out of range",lambda:robot.send_action({**good,"gripper.pos":v}),link)
    rejects(mode+" unexpected key",lambda:robot.send_action({**good,"joint_8.pos":0.1}),link)
    assert (robot._last_cmd_rad,robot._last_cmd_gripper)==before or errors
    robot.disconnect()

for cfg in (
    {"joint_names":[*names[:5],names[0]]},
    {"joint_names":[*names[:5],"gripper",names[5]]},
    {"joint_names":[*names,"extra"]},
    {"feedback_sign":[1]*5+[0]},
    {"feedback_sign":[1]*5+[float("nan")]},
    {"max_relative_target":-0.1},
    {"max_relative_target":float("nan")},
    {"max_relative_target":{"typo":0.1}},
    {"joint_soft_limits_deg":{"joint_1":[10,-10]}},
    {"joint_soft_limits_deg":{"joint_1":[0,float("inf")]}},
    {"joint_soft_limits_deg":{"typo":[-10,10]}},
    {"mapping_inline":{"joint_1":[float("nan"),0]}},
    {"mapping_inline":{"joint_1":[0,0]}},
    {"mapping_inline":{"typo":[1,0]}},
    {"mapping_inline":{"joint_1":[1,0,3]}},
    {"gripper_close_above":float("nan")},
    {"max_stale_s":float("inf")},
    {"home_target_deg_csv":"nan,0,0,0,0,0"},
):
    rejects("config "+str(cfg),lambda:ArmH723Follower(ArmH723FollowerConfig(port="NONE",**cfg)))

with tempfile.TemporaryDirectory() as d:
    p=Path(d)/"bad.json"
    for mapping in ({"joint_1":{"a":1}},{"joint_1":{"a":1,"b":0}},{"joint_1":{"a":float("inf"),"b":0}}):
        p.write_text(json.dumps({"joints":mapping}))
        rejects("invalid/incomplete file "+str(mapping),lambda:ArmH723Follower(ArmH723FollowerConfig(port="NONE",mapping_mode="affine",mapping_file=str(p))))

leader=ArmH723Leader(ArmH723LeaderConfig(port="NONE",gripper_threshold_rad=0.2))
leader.link=Link(struct.pack("<6i",*([100]*6))+b"\x01")
rejects("missing seventh leader channel",leader.get_action,leader.link)
leader.disconnect()
# Seven-channel binary feedback requires explicit calibration, not raw rad.
leader=ArmH723Leader(ArmH723LeaderConfig(port="NONE"))
leader.link=Link(struct.pack("<7i",*([100]*7))+b"\x01")
rejects("uncalibrated binary gripper",leader.get_action,leader.link)
leader.disconnect()
for cfg in ({"max_stale_s":float("nan")},{"gripper_threshold_rad":float("inf")},
            {"gripper_deadband_rad":-0.1},{"gripper_full_scale_rad":0},
            {"gripper_torque_sign":0},{"joint_names":[*names,"extra"]}):
    rejects("leader config "+str(cfg),lambda:ArmH723Leader(ArmH723LeaderConfig(port="NONE",**cfg)))

# Absolute and relative intervals with no intersection cannot authorize a frame.
robot=ArmH723Follower(ArmH723FollowerConfig(port="NONE",max_relative_target=0.01,
                       joint_soft_limits_deg={"joint_1":[30,40]}))
link=Link(); robot.link=link; robot.get_observation()
rejects("disjoint limit intervals",lambda:robot.send_action(action),link)
robot.disconnect()

# Finite inputs can still overflow the affine result.
robot=ArmH723Follower(ArmH723FollowerConfig(port="NONE",mapping_inline={"joint_1":[1e308,0]}))
link=Link(); robot.link=link; robot.get_observation()
rejects("mapped overflow",lambda:robot.send_action({**action,"joint_1.pos":2.0}),link)
robot.disconnect()

# Positive path: valid complete file, valid normalized inputs and integer cap.
with tempfile.TemporaryDirectory() as d:
    p=Path(d)/"valid.json"
    p.write_text(json.dumps({"joints":{n:{"a":1.0,"b":0.0} for n in names}}))
    robot=ArmH723Follower(ArmH723FollowerConfig(port="NONE",mapping_mode="affine",mapping_file=str(p),max_relative_target=0))
    link=Link(); robot.link=link; obs=robot.get_observation()
    robot.send_action(action)
    out=F.FrameParser().feed(link.written[-1])[0][1]
    assert struct.unpack("<6i",out[:24])==tuple(round(obs[n+".pos"]*10000) for n in names)
    robot.disconnect()
print("valid complete calibration and integer zero cap: PASS")
print(f"action validation: {passed} rejected cases; failures={errors}")
assert not errors, errors
