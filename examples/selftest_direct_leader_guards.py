"""Offline direct leader entry audit. No physical serial or motor I/O."""
import struct,time
from _fake_lerobot import stage_fake_lerobot
stage_fake_lerobot()
from lerobot_arm_h723 import frame as F
from lerobot_arm_h723 import arm_h723_leader as M
from lerobot.utils.errors import DeviceNotConnectedError

class Link:
    is_open=True
    def __init__(self,channels=7,locked=0):
        self.ts=time.perf_counter()
        self.p=struct.pack("<"+"i"*channels,*([0]*channels))+bytes([locked])
        self.written=[]
    def latest(self,nid): return self.ts,self.p
    def send(self,frame): self.written.append(frame)
    def close(self): self.is_open=False

def make(**cfg):
    d=M.ArmH723Leader(M.ArmH723LeaderConfig(port="NONE",**cfg))
    l=Link();d.link=l
    return d,l
errors=[]; count=0
def blocked(label,d,l,fn):
    global count
    before=list(l.written)
    try: fn()
    except (ValueError,DeviceNotConnectedError,RuntimeError): 
        if l.written==before: count+=1
        else: errors.append(label+": wrote")
    else: errors.append(label+": accepted")

for case in ("stale","future","nan","short","bad","invalid lock","latched"):
    d,l=make()
    if case=="stale": l.ts-=10
    elif case=="future": l.ts+=10
    elif case=="nan": l.ts=float("nan")
    elif case=="short": l.p=Link(6).p
    elif case=="bad": l.p=b"bad"
    elif case=="invalid lock": l.p=l.p[:-1]+b"\x02"
    else: d._stale_since=time.perf_counter()
    blocked("enable "+case,d,l,d.enable_torque)

d,l=make()
blocked("unacknowledged hold then enable",d,l,d.lock_here)
d,l=make()
res=d.home(verbose=False)
if res.get("reason")!="review_leader_home_blocked" or res.get("ok") or l.written:
    errors.append("live home not blocked")
else: count+=1
d,l=make()
blocked("direct home target loop",d,l,lambda:d._drive_targets([0]*7,0.001))
d,l=make()
res=d.home(verbose=False,dry_run=True)
assert res["reason"]=="dry_run" and not l.written
d,l=make(home_on_connect=True)
d.link=None
original=M.SerialLink
def forbidden(*a,**k): raise AssertionError("serial opened before config gate")
M.SerialLink=forbidden
try:
    d.connect()
except ValueError: count+=1
except AssertionError: errors.append("home_on_connect opened serial")
else: errors.append("home_on_connect accepted")
finally: M.SerialLink=original

d,l=make(nest_deg_csv="nan,0,0,0,0,0")
try:
    d.capture_nest(verbose=False)
except ValueError: count+=1
else: errors.append("invalid fixed nest accepted")
d,l=make()
d.enable_torque()
assert F.FrameParser().feed(l.written[-1])==[(F.ID_LEADER_ENABLE,b"\x01")]
d.disconnect()
ids=[nid for blob in l.written for nid,p in F.FrameParser().feed(blob)]
assert ids==[F.ID_LEADER_ENABLE,F.ID_LEADER_HOLD]
# A valid packet after a detected failure cannot reauthorize enable.
d,l=make()
l.ts-=10
blocked("initial loss",d,l,d.enable_torque)
l.ts=time.perf_counter()
blocked("fresh data after latched loss",d,l,d.enable_torque)

# Read-only home preview validates configuration and protocol, not actuation.
for cfg,reason in (({"home_move_gripper":True},"review_sensor_only_gripper"),
                   ({"home_target_deg":(float("nan"),0,0,0,0,0)},"invalid_home_config"),
                   ({"home_rounds":0},"invalid_home_config"),
                   ({"home_max_s":float("inf")},"invalid_home_config")):
    d,l=make(**cfg)
    res=d.home(verbose=False,dry_run=True)
    assert res["reason"]==reason and not res["ok"] and not l.written,(cfg,res)
    count+=1
d,l=make(); l.p=Link(6).p
res=d.home(verbose=False,dry_run=True)
assert res["reason"]=="current_seven_channel_required" and not l.written
count+=1
for nest in ("1,2,3","1,2,3,4,5,6,7","a,0,0,0,0,0"):
    d,l=make(nest_deg_csv=nest)
    blocked("invalid explicit nest "+nest,d,l,lambda:d.capture_nest(verbose=False))
    assert d.home_nest_deg is None and not d.nest_ok
print("read-only home preview and malformed configuration checks: PASS")
print("valid explicit enable and existing default cleanup: PASS")
print(f"direct leader guards: {count} rejected; failures={errors}")
assert not errors,errors
