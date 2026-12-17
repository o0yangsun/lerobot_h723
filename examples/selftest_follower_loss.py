"""Deterministic tests of follower feedback loss and policy actions, no serial devices."""
import math
import struct
import time
from _fake_lerobot import stage_fake_lerobot
stage_fake_lerobot()
from lerobot_arm_h723 import frame as F
from lerobot_arm_h723.arm_h723_follower import ArmH723Follower, ArmH723FollowerConfig
from lerobot.utils.errors import DeviceNotConnectedError

PAYLOAD = struct.pack("<12i", *([100]*6+[0]*6))+bytes([0,1,0])
ACTION = {f"joint_{i}.pos": 0.2 for i in range(1,7)}
class Link:
    is_open=True
    def __init__(self):
        self.ts=time.perf_counter()
        self.payload=PAYLOAD
        self.written=[]
        self.lose_after_write=False
    def latest(self,nid):
        if self.payload is None: return None
        return self.ts,self.payload
    def latest_age_s(self,nid):
        return time.perf_counter()-self.ts
    def send(self,frame):
        self.written.append(frame)
        if self.lose_after_write: self.ts=time.perf_counter()-10
    def close(self):
        self.is_open=False

def pair(**kwargs):
    robot=ArmH723Follower(ArmH723FollowerConfig(port="NO_HARDWARE",use_gripper=False,**kwargs))
    link=Link()
    robot.link=link
    robot.get_observation()
    return robot,link

errors=[]
def refused(label,fn,link):
    before=list(link.written)
    try: fn()
    except DeviceNotConnectedError: pass
    else: errors.append(label+": no exception")
    if link.written!=before: errors.append(label+": wrote a target")

for cap in (None,0.2):
    robot,link=pair(max_relative_target=cap,hold_last_on_stale=True)
    robot.send_action(ACTION)
    held=list(link.written)
    link.ts=time.perf_counter()-10
    # Policy path: no intervening get_observation call.
    refused("stale policy cap="+str(cap),lambda: robot.send_action(ACTION),link)
    link.ts=time.perf_counter()
    robot.get_observation()
    refused("fresh packet cannot rearm",lambda: robot.send_action(ACTION),link)
    robot.disconnect(hold_position=True)
    if link.written!=held: errors.append("faulted close changed held command")

for name,payload,delta in (("invalid length",b"bad",0),("missing",None,0),("future",PAYLOAD,10),("nan timestamp",PAYLOAD,float("nan"))):
    robot,link=pair()
    link.payload=payload; link.ts=time.perf_counter()+delta
    refused(name,lambda: robot.send_action(ACTION),link)
    robot.disconnect()

robot,link=pair(hold_last_on_stale=True)
link.ts=time.perf_counter()-10
robot.get_observation() # legacy diagnostic cache must not authorize motion
refused("cached observation",lambda: robot.send_action(ACTION),link)
robot.disconnect()

robot,link=pair(home_on_episode_end=True,home_target_deg_csv="20,0,0,0,0,0",home_gripper="hold")
link.lose_after_write=True
try:
    result=robot.home(verbose=False,force=True)
    if result.get("ok") or result.get("reason")!="stale_uplink": errors.append("home reported wrong result: "+str(result))
except Exception as e:
    errors.append("home escaped exception: "+type(e).__name__)
if len(link.written)!=1: errors.append("home did not stop after first target: "+str(len(link.written)))
robot.disconnect()
# Fresh wire data does not make an old decoded relative-limit base fresh.
robot,link=pair(max_relative_target=0.2)
robot.last_frame_mono=time.perf_counter()-10
link.ts=time.perf_counter()
refused("fresh packet / stale decoded base",lambda: robot.send_action(ACTION),link)
robot.disconnect()

# Default observation path must not silently return stale dataset state.
robot,link=pair()
link.ts=time.perf_counter()-10
refused("default stale observation",robot.get_observation,link)
robot.disconnect()

# Recheck freshness immediately before transmission, not just at method entry.
robot,link=pair()
original=robot.limits.clamp
def expire_during_calculation(name,val):
    link.ts=time.perf_counter()-10
    return original(name,val)
robot.limits.clamp=expire_during_calculation
refused("feedback expires during mapping",lambda: robot.send_action(ACTION),link)
robot.disconnect()

# Dual-arm home has a separate leader transmission path. A deliberately
# frozen review candidate must not touch either link, even with fresh data.
from types import SimpleNamespace
robot,link=pair()
leader_link=Link()
leader=SimpleNamespace(link=leader_link,home_nest_deg=[0,-30,30,0,0,0])
result=robot.home_with_leader(leader,verbose=False,wait_unlock=False)
if result.get("reason")!="review_dual_home_blocked" or result.get("ok") or link.written or leader_link.written:
    errors.append("dual-arm home review gate failed")
robot.disconnect()
print("follower policy/home feedback loss: "+("PASS" if not errors else "; ".join(errors)))
assert not errors, errors
