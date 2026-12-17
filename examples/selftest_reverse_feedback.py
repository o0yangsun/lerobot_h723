"""Host-only reverse feedback regression; no actual serial I/O."""
import struct,time,math
from _fake_lerobot import stage_fake_lerobot
stage_fake_lerobot()
from lerobot_arm_h723 import frame as F
from lerobot_arm_h723.arm_h723_leader import ArmH723Leader,ArmH723LeaderConfig
from lerobot.utils.errors import DeviceNotConnectedError
names=[f"joint_{i}" for i in range(1,7)]
good=dict(zip([n+".pos" for n in names],[.1,-.2,.3,.4,.5,.6]))
class Link:
    is_open=True
    def __init__(self,channels=7,locked=1):
        self.ts=time.perf_counter()
        self.p=struct.pack("<"+"i"*channels,*([1000,-2000,3000,4000,5000,6000,8000][:channels]))+bytes([locked])
        self.written=[]
    def latest(self,nid): return self.ts,self.p
    def send(self,frame): self.written.append(frame)
    def close(self): self.is_open=False
def make(channels=7,locked=1,**cfg):
    d=ArmH723Leader(ArmH723LeaderConfig(port="NONE",joint_names=names,**cfg))
    l=Link(channels,locked); d.link=l
    return d,l
errors=[]; rejected=0
def reject(label,d,l,action):
    global rejected
    before=list(l.written)
    try: d.send_feedback(action)
    except (ValueError,DeviceNotConnectedError,OverflowError,struct.error):
        if l.written!=before: errors.append(label+": wrote before rejection")
        else: rejected+=1
    else: errors.append(label+": accepted")
for key in good:
    for v in (float("nan"),float("inf"),float("-inf"),True,"0.2"):
        d,l=make(auto_enable=True)
        reject(key+" "+str(v),d,l,{**good,key:v})
    d,l=make()
    reject("missing "+key,d,l,{k:v for k,v in good.items() if k!=key})
d,l=make(); reject("unknown channel",d,l,{**good,"joint_8.pos":0})
d,l=make(); reject("out of bounds",d,l,{**good,"joint_2.pos":1.0})
d,l=make(6); reject("legacy short frame",d,l,good)
d,l=make(locked=0,auto_enable=True); reject("unlocked auto enable",d,l,good)
d,l=make(); l.ts-=10; reject("stale",d,l,good)
l.ts=time.perf_counter(); reject("same session recovery",d,l,good)
d,l=make(); l.p=b"bad"; reject("invalid length",d,l,good)
d,l=make(); l.ts+=10; reject("future timestamp",d,l,good)
d,l=make(); d.send_feedback(good)
frames=[x for blob in l.written for x in F.FrameParser().feed(blob)]
expected=tuple(round(v*10000) for v in good.values())+(8000,)
if len(frames)!=1 or frames[0][0]!=F.ID_LEADER_TARGET or len(frames[0][1])!=29 or struct.unpack("<7i",frames[0][1][:28])!=expected:
    errors.append("current 7-channel target/raw sensor tail mismatch")
# Positive seven-config path: normalized gripper feedback must never
# substitute for the latest raw sensor measurement in the wire tail.
d=ArmH723Leader(ArmH723LeaderConfig(port="NONE",gripper_threshold_rad=0.2))
l=Link(); d.link=l
d.send_feedback({**good,"gripper.pos":1.0})
l.p=struct.pack("<7i",1000,-2000,3000,4000,5000,6000,-4500)+b"\x01"
l.ts=time.perf_counter()
d.send_feedback({**good,"gripper.pos":0.0})
f=[F.FrameParser().feed(blob)[0] for blob in l.written]
assert [struct.unpack("<i",x[1][24:28])[0] for x in f]==[8000,-4500]
assert all(x[0]==F.ID_LEADER_TARGET and len(x[1])==29 and x[1][-1]==1 for x in f)
for v in (float("nan"),float("inf"),-1,2,True):
    reject("bad gripper feedback "+str(v),d,l,{**good,"gripper.pos":v})

for flag in (0,2,256,True):
    d,l=make(target_flag=flag)
    reject("bad target flag "+str(flag),d,l,good)

# Recheck between validation and write.
for mode in ("expired","unlocked"):
    d,l=make()
    original=l.latest
    count=[0]
    def changed(nid):
        count[0]+=1
        if count[0]==2:
            if mode=="expired": l.ts-=10
            else: l.p=l.p[:-1]+b"\x00"
        return original(nid)
    l.latest=changed
    reject("changed before TX "+mode,d,l,good)

# A previously asserted host enable flag cannot replace observed lock state.
d,l=make(locked=0); d._torque_enabled=True
reject("host enable flag without observed lock",d,l,good)
print("positive 29-byte targets and fresh raw sensor tail: PASS")
print(f"reverse feedback: {rejected} rejected; failures={errors}")
assert not errors, errors
