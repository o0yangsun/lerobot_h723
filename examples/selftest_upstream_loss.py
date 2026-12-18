"""Actual device methods, deterministic injected RX timestamps, no device access."""
import struct
import time
from _fake_lerobot import stage_fake_lerobot
stage_fake_lerobot()
from lerobot_arm_h723 import frame as F
from lerobot_arm_h723.arm_h723_leader import ArmH723Leader, ArmH723LeaderConfig
from lerobot_arm_h723.arm_h723_follower import ArmH723Follower, ArmH723FollowerConfig
from lerobot.utils.errors import DeviceNotConnectedError

class Link:
    is_open = True
    def __init__(self, nid, payload):
        self.nid, self.payload = nid, payload
        self.ts = time.perf_counter()
        self.written = []
    def latest(self,nid):
        return (self.ts,self.payload) if nid==self.nid else None
    def send(self,frame):
        self.written.append(frame)
    def close(self):
        self.is_open=False

names=[f"joint_{i}" for i in range(1,7)]
leader=ArmH723Leader(ArmH723LeaderConfig(port="NO_HARDWARE", joint_names=names, hold_last_on_stale=True))
robot=ArmH723Follower(ArmH723FollowerConfig(port="NO_HARDWARE", use_gripper=False))
lp=struct.pack("<6i",1000,-2000,3000,4000,5000,6000)+b"\x01"
fp=struct.pack("<12i",*([100]*6+[0]*6))+bytes([0,1,0])
ll=Link(F.ID_LEADER_UP,lp); fl=Link(F.ID_FOLLOWER_UP,fp)
leader.link=ll; robot.link=fl
def tick():
    fl.ts=time.perf_counter()
    robot.get_observation()
    robot.send_action(leader.get_action())
tick()
assert len(fl.written)==1
held=fl.written[-1]
ll.ts=time.perf_counter()-10
errors=[]
for i in range(3):
    try: tick()
    except DeviceNotConnectedError: pass
    else: errors.append("stale leader returned a command")
if fl.written!=[held]: errors.append("upstream stale loop sent new 0x21 frames")
ll.ts=time.perf_counter()
try: tick()
except DeviceNotConnectedError: pass
else: errors.append("same-session automatic recovery was allowed")
before=list(fl.written)
robot.disconnect()
if fl.written!=before: errors.append("generic disconnect transmitted a replacement target")
leader.disconnect()
print("actual device-method loop: " + ("PASS" if not errors else "; ".join(errors)))
assert not errors, errors
