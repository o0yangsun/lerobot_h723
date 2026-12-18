"""Real SerialLink methods, fault-injected pyserial stub; no hardware."""
import threading,time
import serial
from _fake_lerobot import stage_fake_lerobot
stage_fake_lerobot()
from lerobot_arm_h723.frame import SerialLink,build_frame,ID_LEADER_UP

class Port:
    def __init__(self,**kw):
        self.kw=kw
        self.is_open=True
        self.rx=bytearray()
        self.writes=[]
        self.mode="full"
        self.rx_fail=False
        self.enter=threading.Event()
        self.release=threading.Event()
        self.overlap=False
        self.writing=False
        self.flushes=0
    def reset_input_buffer(self): pass
    def reset_output_buffer(self): pass
    @property
    def in_waiting(self):
        if self.rx_fail: raise OSError("RX failed")
        return len(self.rx)
    def read(self,n):
        time.sleep(.001)
        b=bytes(self.rx[:n]); del self.rx[:n]
        return b
    def write(self,b):
        if not self.is_open: raise OSError("closed")
        if self.writing: self.overlap=True
        self.writing=True
        try:
            self.writes.append(bytes(b))
            if self.mode=="block":
                self.enter.set()
                assert self.release.wait(2)
                if not self.is_open: self.overlap=True
            if self.mode=="error": raise serial.SerialTimeoutException("injected")
            if self.mode=="short": return len(b)-1
            if self.mode=="zero": return 0
            if self.mode=="none": return None
            return len(b)
        finally: self.writing=False
    def flush(self): self.flushes+=1
    def close(self):
        if self.writing: self.overlap=True
        self.is_open=False

serial.Serial=Port
FRAME=build_frame(ID_LEADER_UP,b"fixture")
errors=[]; checks=0
def check(ok,label):
    global checks
    if ok: checks+=1
    else: errors.append(label)
def wait_for(fn):
    end=time.monotonic()+1
    while time.monotonic()<end:
        if fn(): return True
        time.sleep(.002)
    return False
def make():
    link=SerialLink("NO_HARDWARE"); return link,link._ser
def rejected(fn):
    try: fn()
    except (OSError,RuntimeError): return True
    return False

for mode in ("short","zero","none","error"):
    l,p=make()
    p.rx.extend(FRAME)
    assert wait_for(lambda:l.latest(ID_LEADER_UP) is not None)
    p.mode=mode
    check(rejected(lambda:l.send(FRAME)),mode+" write rejected")
    check(l.tx_frames==0 and l.tx_bytes==0,mode+" no success counter")
    check(not l.is_open and l.latest(ID_LEADER_UP) is None,mode+" fault invalidates feedback")
    n=len(p.writes); p.mode="full"
    check(rejected(lambda:l.send(FRAME)) and len(p.writes)==n,mode+" no retry after fault")
    l.close()
l,p=make()
check(p.kw.get("write_timeout",0)>0,"bounded pyserial write")
p.rx.extend(FRAME)
assert wait_for(lambda:l.latest(ID_LEADER_UP) is not None)
p.rx_fail=True
check(wait_for(lambda:not l.is_open),"RX exception latches")
check(l.latest(ID_LEADER_UP) is None,"RX exception invalidates cache")
n=len(p.writes)
check(rejected(lambda:l.send(FRAME)) and len(p.writes)==n,"RX exception blocks TX")
l.close()
l,p=make()
p.rx.extend(FRAME[:3]); time.sleep(.01); p.rx.extend(FRAME[3:]+FRAME)
check(wait_for(lambda:l.rx_frames==2),"split and concatenated RX")
l.send(FRAME)
check(l.tx_frames==1 and l.tx_bytes==len(FRAME),"full write counts")
check(p.flushes==0,"no potentially unbounded flush")
l.close()
check(not l.is_open and l.latest(ID_LEADER_UP) is None,"close clears cache")
n=len(p.writes)
check(rejected(lambda:l.send(FRAME)) and len(p.writes)==n,"closed link refuses write")
l.close()

l,p=make(); p.mode="block"
out=[]
def send():
    try: l.send(FRAME); out.append("ok")
    except (OSError,RuntimeError): out.append("rejected")
a=threading.Thread(target=send); a.start(); assert p.enter.wait(1)
b=threading.Thread(target=send); b.start()
c=threading.Thread(target=l.close); c.start()
time.sleep(.1)
p.release.set()
for t in (a,b,c): t.join(3); assert not t.is_alive()
check(not p.overlap,"close serialized with in-flight write")
check(len(p.writes)==1,"queued write rejected on close")
check(not l.is_open and l.latest(ID_LEADER_UP) is None,"concurrent close final state")
print(f"serial transport: {checks} checks passed; failures={errors}")
assert not errors,errors
