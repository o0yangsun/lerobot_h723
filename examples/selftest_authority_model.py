"""Deterministic offline review model tests; arbitrary tick values, no devices."""
import sys
from pathlib import Path
import random
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from review.authority_model import Gate, State

checks=0
def check(condition, label):
    global checks
    assert condition,label
    checks+=1

def sample(g,t,source,seq=0,epoch=None,received=None,**kw):
    return g.feedback(t,g.epoch if epoch is None else epoch,source,seq,
                      t if received is None else received,
                      fresh_event=kw.get("fresh_event",True),valid=kw.get("valid",True))
def grant(g,t,mode="teleop",**kw):
    return g.authorize(t,kw.get("epoch",g.epoch),mode,approved=kw.get("approved",True),
                       transition_verified=kw.get("transition_verified",True))
def cmd(g,t,seq=0,mode="teleop",payload=b"command",**kw):
    return g.action(t,kw.get("epoch",g.epoch),mode,seq,kw.get("issued",t),payload,
                    validated=kw.get("validated",True))
def setup(mode="teleop"):
    g=Gate(10,5,8)
    assert g.connect(0,1)
    for src in ("leader","follower"):
        assert sample(g,0,src)
    assert grant(g,1,mode)
    return g

g=Gate(10,5,8)
check(not cmd(g,0),"disconnected action")
check(not grant(g,0),"disconnected grant")
check(g.connect(0,1) and g.state is State.READ_ONLY,"first connection")
check(not g.connect(0,2),"cannot replace active connection epoch")
check(not cmd(g,0),"read-only action")
check(not grant(g,0),"no feedback")
check(sample(g,1,"leader"),"leader feedback")
check(not grant(g,1),"missing follower")
check(not sample(g,1,"follower",epoch=0),"old epoch")
check(not sample(g,1,"follower",fresh_event=False),"cached event")
check(not sample(g,1,"follower",received=2),"future event")
check(sample(g,1,"follower"),"follower feedback")
check(not grant(g,1,approved=False),"no approval")
check(not grant(g,1,transition_verified=False),"no transition evidence")
check(not grant(g,1,epoch=0),"old authorization")
check(grant(g,2),"authorized")
check(not grant(g,2,"policy"),"no live mode switch")
check(not cmd(g,2,mode="policy"),"wrong source mode")
check(not cmd(g,2,epoch=0),"wrong epoch")
check(not cmd(g,2,issued=1),"pregrant action")
check(not cmd(g,2,issued=3),"future action")
check(not cmd(g,2,validated=False),"invalid action")
check(not cmd(g,2,payload=bytearray(b"x")),"mutable payload")
check(not cmd(g,2,payload=b""),"empty payload")
check(cmd(g,2,payload=b"vehicle-A"),"first command")
check(not cmd(g,3,seq=0),"duplicate sequence")
check(not cmd(g,3,seq=-1),"older sequence")
check(cmd(g,4,seq=1,payload=b"vehicle-B"),"new action")
check(not cmd(g,5,seq=2,issued=3),"regressing issue time")
check(not sample(g,5,"leader",seq=0),"repeated feedback sequence")
check(not sample(g,5,"leader",seq=1,received=0),"regressing RX time")
check(not sample(g,6,"leader",seq=1,fresh_event=False),"cached feedback cannot refresh")
check(g.held==b"vehicle-B" and g.accepted_count==2,"rejects preserve held bytes")
check(not cmd(g,9,seq=2,issued=4),"action expiry boundary")
check(g.state is State.ACTIVE,"expired action rejected without renewing idle")
check(not sample(g,11,"leader",seq=2),"late feedback cannot hide timeout")
check(g.state is State.FAULT_LATCHED and g.reason=="feedback_timeout","feedback fault")
check(not cmd(g,11,seq=3),"faulted action")
check(not grant(g,11),"same epoch grant cannot clear fault")
check(not g.begin_recovery(11,1),"duplicate recovery epoch")
check(not g.begin_recovery(11,0),"rollback recovery epoch")
check(g.begin_recovery(12,2) and g.state is State.RECOVERY_PENDING,"new recovery epoch")
check(not sample(g,12,"follower",epoch=1),"old session feedback")
check(not sample(g,12,"follower",received=11),"pre-recovery received time")
check(not grant(g,12),"recovery requires fresh feedback")
check(sample(g,12,"leader") and sample(g,12,"follower"),"new feedback")
check(not grant(g,12,approved=False),"recovery requires explicit approval")
check(not grant(g,12,transition_verified=False),"recovery requires transition evidence")
check(grant(g,13),"candidate recovery authorized")
check(not cmd(g,13,epoch=1),"old session action")
check(not cmd(g,13,issued=12),"queued pregrant action")
check(g.held==b"vehicle-B","rearm does not overwrite command")
check(cmd(g,13,payload=b"vehicle-C"),"new session command")
g.disconnect(14)
check(g.held==b"vehicle-C" and g.state is State.DISCONNECTED,"disconnect retains command")
check(not g.connect(14,2),"reconnect cannot reuse epoch")
check(g.connect(14,3) and g.state is State.RECOVERY_PENDING,"reconnect read-only recovery")
check(not cmd(g,14),"reconnect alone grants nothing")

g=setup("policy")
check(cmd(g,1,mode="policy",payload=b"policy"),"policy mode")
check(sample(g,8,"follower",seq=1),"refresh follower")
g.poll(9)
check(g.state is State.FAULT_LATCHED and g.reason=="action_idle_timeout","idle deadline boundary")
check(g.held==b"policy","idle preserves command")
g=setup()
check(not sample(g,2,"follower",seq=1,valid=False),"invalid fresh feedback")
check(g.state is State.FAULT_LATCHED,"invalid required feedback latches")
g=setup()
g.disconnect(2)
check(g.connect(2,2) and g.state is State.RECOVERY_PENDING,"authorization without action still requires recovery")
g=setup("policy")
check(cmd(g,1,mode="policy",payload=b"keep"),"vehicle cache")
check(g.fault(2,1,"operator_revoked"),"explicit revoke")
check(g.begin_recovery(3,2),"new reverse session")
check(sample(g,3,"leader"),"reverse leader sample")
check(grant(g,3,"reverse"),"reverse only needs leader")
check(cmd(g,3,mode="reverse",payload=b"reverse"),"reverse accepted")
check(g.held==b"keep","reverse never changes vehicle cache")
check(not g.fault(4,1,"old fault"),"old epoch fault cannot revoke current")
check(g.state is State.ACTIVE,"old epoch fault ignored")
try:
    g.poll(3)
except ValueError:
    check(g.now==4,"clock rollback rejected without mutation")
else:
    raise AssertionError("clock rollback accepted")

# Preserve actual full vehicle wire frames, including signed gripper and
# control/process fields. The gate itself consumes opaque validated bytes.
from _fake_lerobot import stage_fake_lerobot
stage_fake_lerobot()
from lerobot_arm_h723 import frame as F
wire=F.build_frame(F.ID_FOLLOWER_TARGET,F.encode_follower_target(
    [0.1,-0.2,0.3,-0.4,0.5,-0.6],gripper=-40,control_state=1,process_state=0))
replacement=F.build_frame(F.ID_FOLLOWER_TARGET,F.encode_follower_target(
    [0.2,-0.3,0.4,-0.5,0.6,-0.7],gripper=40,control_state=1,process_state=1))
g=setup()
check(len(wire)==33 and cmd(g,1,payload=wire),"complete actual frame accepted")
check(g.fault(2,1,"loss") and g.held==wire,"all wire fields held")
check(g.begin_recovery(3,2),"wire recovery")
check(sample(g,3,"leader") and sample(g,3,"follower"),"wire fresh feedback")
check(grant(g,4),"wire grant")
check(not cmd(g,4,epoch=1,payload=replacement) and g.held==wire,"old session wire rejected")
check(not cmd(g,4,payload=replacement,validated=False) and g.held==wire,"invalid wire candidate rejected")
check(cmd(g,4,payload=replacement) and g.held==replacement,"authorized new frame replaces held")
check(F.FrameParser().feed(g.held)==F.FrameParser().feed(replacement),"held wire unchanged")

# Reproducible adversarial event traces. This is an invariant test of the
# model, not proof of all state transitions or an actual transport.
rng=random.Random(723)
events=accepted=0
for trial in range(250):
    g=Gate(10,5,8)
    for step in range(100):
        t=g.now+rng.choice((0,0,1,1,2,8))
        old_held=g.held; old_count=g.accepted_count; old_epoch=g.epoch
        op=rng.randrange(9)
        ep=g.epoch+rng.choice((-1,0,0,1))
        mode=rng.choice(("teleop","policy","reverse"))
        data=b"fixture"+bytes((step,))
        result=False
        if op==0: result=g.connect(t,ep)
        elif op==1: g.disconnect(t)
        elif op==2: result=g.begin_recovery(t,ep)
        elif op==3: result=sample(g,t,rng.choice(("leader","follower")),seq=step,epoch=ep,received=t-rng.choice((0,0,12)),fresh_event=rng.choice((True,True,False)))
        elif op==4: result=grant(g,t,mode,epoch=ep,approved=rng.choice((True,True,False)),transition_verified=rng.choice((True,True,False)))
        elif op==5: result=cmd(g,t,step,mode,data,epoch=ep,issued=t-rng.choice((0,0,6)),validated=rng.choice((True,True,False)))
        elif op==6: result=g.fault(t,ep,"injected")
        elif op==7: g.poll(t)
        else:
            # Exercise valid paths often enough to cover accepted actions.
            if g.state is State.DISCONNECTED: result=g.connect(t,g.epoch+1)
            elif g.state is State.FAULT_LATCHED: result=g.begin_recovery(t,g.epoch+1)
            elif g.state in (State.READ_ONLY,State.RECOVERY_PENDING):
                sample(g,t,"leader",seq=step)
                sample(g,t,"follower",seq=step)
                result=grant(g,t,mode)
            elif g.state is State.ACTIVE:
                op=5; mode=g.mode
                result=cmd(g,t,step,mode,data)
        assert g.epoch>=old_epoch
        assert g.accepted_count==old_count+(1 if op==5 and result else 0)
        if op==5 and result:
            assert g.state is State.ACTIVE
            assert g.held==(data if mode in ("teleop","policy") else old_held)
            accepted+=1
        else:
            assert g.held==old_held
        if g.state is not State.ACTIVE:
            assert g.mode is None
        else:
            assert g._fresh(g.mode) and g.now-g.last_action_at<g.idle_ttl
        events+=1
assert accepted>0
print(f"authority contract: {checks} directed checks; {events} trace events; {accepted} accepted actions; PASS")
