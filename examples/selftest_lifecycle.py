"""Device lifecycle fault injection, using real device methods and fake resources."""
import time,struct
from _fake_lerobot import stage_fake_lerobot
stage_fake_lerobot()
from lerobot_arm_h723 import arm_h723_leader as L, arm_h723_follower as R, frame as F

class Link:
    made=[]
    def __init__(self,*a,**k):
        self.is_open=True; self.closed=0; self.written=[]; self.fail_close=False
        Link.made.append(self)
    def latest(self,nid):
        p=(struct.pack("<7i",*([100]*7))+b"\x00" if nid==F.ID_LEADER_UP else
           struct.pack("<12i",*([100]*6+[0]*6))+bytes([0,1,0]))
        return time.perf_counter(),p
    def rx_hz(self,nid): return 50
    def send(self,b): self.written.append(b)
    def close(self):
        self.closed+=1
        if self.fail_close: raise OSError("close fault")
        self.is_open=False
class Cam:
    def __init__(self,fail=False):
        self.is_connected=False; self.fail=fail; self.fail_close=False; self.closed=0
    def connect(self):
        self.is_connected=True
        if self.fail: raise RuntimeError("camera start fault")
    def disconnect(self):
        self.closed+=1
        if self.fail_close: raise RuntimeError("camera close fault")
        self.is_connected=False
L.SerialLink=R.SerialLink=Link
def leader(): return L.ArmH723Leader(L.ArmH723LeaderConfig(port="NONE",gripper_threshold_rad=.2))
def follower(): return R.ArmH723Follower(R.ArmH723FollowerConfig(port="NONE"))
def fail(): raise RuntimeError("configure fault")
checks=0; errors=[]
def check(ok,label):
    global checks
    if ok: checks+=1
    else: errors.append(label)
def raises(fn):
    try: fn()
    except Exception: return True
    return False
for factory in (leader,follower):
    d=factory();d.configure=fail
    check(raises(d.connect),"configure exception propagated")
    old=Link.made[-1]
    check(d.link is None and old.closed==1 and not old.written,"configure rollback without TX")
    d.configure=lambda:None
    check(not raises(d.connect),"retry after successful rollback")
    if d.link is not None: d.disconnect()

d=follower();a,b=Cam(),Cam(True);d.cameras={"one":a,"two":b}
check(raises(d.connect),"partial camera start error")
old=Link.made[-1]
check(old.closed==1 and d.link is None and not old.written,"camera startup serial rollback")
check(not a.is_connected and not b.is_connected,"both partially started cameras rolled back")
d=follower();a,b=Cam(),Cam();d.cameras={"one":a,"two":b};d.connect()
old=d.link; old.fail_close=True
check(raises(d.disconnect),"close failure reported")
check(not a.is_connected and not b.is_connected,"camera cleanup despite serial close fault")
check(d.link is old,"failed close retained for retry")
old.fail_close=False;d.disconnect()
check(d.link is None,"serial close retry completed")

d=follower();a,b=Cam(),Cam();d.cameras={"one":a,"two":b};d.connect()
a.fail_close=True
check(raises(d.disconnect),"camera close failure reported")
check(not b.is_connected,"other camera still released")
a.fail_close=False;d.disconnect()
check(not a.is_connected and d.link is None,"camera cleanup retry without serial")

d=leader();d.connect();old=d.link;old.is_open=False
n=len(Link.made)
check(raises(d.connect) and len(Link.made)==n and d.link is old,"faulted descriptor not replaced")
d.disconnect()
d.connect()
check(d.link is not old and d._stale_since is None and not d._torque_enabled,"new leader session resets flags")
d.disconnect()

d=follower();d.connect();d.get_observation()
d.send_action({f"joint_{i}.pos":.1 for i in range(1,7)})
d.disconnect();d.connect()
check(not d._has_obs and not d._has_cmd and d.last_frame_mono==0,"new follower session resets flags")
d.disconnect()
print(f"lifecycle: {checks} checks passed; failures={errors}")
assert not errors,errors
