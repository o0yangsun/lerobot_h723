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
        self.reset_input_calls=0
        self.reset_output_calls=0
        self.reset_fail=False
        self.dtr_fail=False
        self._dtr=True
        self.dtr_history=[]
    @property
    def dtr(self): return self._dtr
    @dtr.setter
    def dtr(self,value):
        if self.dtr_fail: raise OSError("DTR control line unsupported")
        self._dtr=bool(value)
        self.dtr_history.append(self._dtr)
    def reset_input_buffer(self):
        self.reset_input_calls += 1
        if self.reset_fail: raise OSError("input buffer reset unsupported")
    def reset_output_buffer(self):
        self.reset_output_calls += 1
        if self.reset_fail: raise OSError("output buffer reset unsupported")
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

real_serial=serial.Serial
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
    check(p.reset_input_calls==2 and p.reset_output_calls==2,
          mode+" new session clears buffers before and after the DTR boundary")
    check(p.dtr_history[:2]==[False,True],mode+" explicitly toggles CDC DTR for a new session")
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
check(p.dtr_history[-1] is False,"close deasserts DTR to close the CDC session")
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
# Concurrent healthy sends: every frame is one nonoverlapping driver write.
l,p=make()
frames=[build_frame(ID_LEADER_UP,bytes([i])) for i in range(32)]
barrier=threading.Barrier(4)
failures=[]
def batch(k):
    try:
        barrier.wait(2)
        for frame in frames[k::4]: l.send(frame)
    except Exception as e: failures.append(str(e))
threads=[threading.Thread(target=batch,args=(k,)) for k in range(4)]
for t in threads: t.start()
for t in threads: t.join(3); assert not t.is_alive()
check(not failures and not p.overlap and sorted(p.writes)==sorted(frames),"32 concurrent healthy frames intact")
check(l.tx_frames==32 and l.tx_bytes==sum(map(len,frames)),"concurrent counters")
l.close()

# A parser exception must invalidate the whole link, not leave a dead
# reader with a seemingly healthy descriptor and a cached observation.
l,p=make()
p.rx.extend(FRAME)
assert wait_for(lambda:l.latest(ID_LEADER_UP) is not None)
def broken_parser(chunk): raise RuntimeError("parser fault")
l.parser.feed=broken_parser
p.rx.extend(FRAME)
check(wait_for(lambda:not l.is_open),"parser fault latches")
check(l.latest(ID_LEADER_UP) is None and l.fault_reason.startswith("RX:"),"parser fault clears feedback")
check(rejected(lambda:l.send(FRAME)) and not p.writes,"parser fault blocks TX")
l.close()

# RX failure while write is already in flight: delivery is ambiguous,
# not retractable. Do not count success or permit further writes.
l,p=make();p.mode="block";out=[]
a=threading.Thread(target=send);a.start();assert p.enter.wait(1)
p.rx_fail=True
assert wait_for(lambda:not l.is_open)
p.release.set();a.join(3);assert not a.is_alive()
check(out==["rejected"] and l.tx_frames==0,"RX fault during TX reports uncertainty")
check(rejected(lambda:l.send(FRAME)) and len(p.writes)==1,"faulted in-flight write not repeated")
l.close()

# A suspended reader may find old buffered bytes after resuming. Reject
# rather than re-stamp them as fresh. Use short test-only gap window.
class GapPort(Port):
    def read(self,n):
        if not self.enter.is_set():
            self.enter.set()
            assert self.release.wait(2)
        return super().read(n)
serial.Serial=GapPort
l=SerialLink("NO_HARDWARE",rx_gap_timeout_s=.08);p=l._ser
assert p.enter.wait(1)
p.rx.extend(FRAME)
time.sleep(.12)
p.release.set()
check(wait_for(lambda:not l.is_open),"reader stall faults before buffered publication")
check(l.latest(ID_LEADER_UP) is None and l.rx_frames==0,"reader gap cannot restamp buffered frame")
check(rejected(lambda:l.send(FRAME)) and not p.writes,"reader gap blocks TX")
l.close()
serial.Serial=Port

# Reader-thread startup failure closes the already-open descriptor.
created=[]
def factory(**kw):
    p=Port(**kw);created.append(p);return p
serial.Serial=factory
original_start=threading.Thread.start
def fail_start(self): raise RuntimeError("thread start failure")
threading.Thread.start=fail_start
try:
    check(rejected(lambda:SerialLink("NO_HARDWARE")),"thread startup failure propagated")
    check(len(created)==1 and not created[0].is_open,"thread startup rolls back descriptor")
finally:
    threading.Thread.start=original_start
    serial.Serial=Port

# A new session must fail closed if either driver buffer cannot be cleared.
created=[]
def reset_failure_factory(**kw):
    p=Port(**kw);p.reset_fail=True;created.append(p);return p
serial.Serial=reset_failure_factory
check(rejected(lambda:SerialLink("NO_HARDWARE")),"buffer reset failure refuses new session")
check(len(created)==1 and not created[0].is_open,
      "buffer reset failure closes the just-opened descriptor")
serial.Serial=Port


// A driver that cannot change DTR cannot establish the firmware-side session
// boundary. Fail closed and release the just-opened descriptor.
created=[]
def dtr_failure_factory(**kw):
    p=Port(**kw);p.dtr_fail=True;created.append(p);return p
serial.Serial=dtr_failure_factory
check(rejected(lambda:SerialLink("NO_HARDWARE")),"DTR boundary failure refuses new session")
check(len(created)==1 and not created[0].is_open,
      "DTR boundary failure closes the just-opened descriptor")
serial.Serial=Port

# Exercise the real pyserial driver through an OS pseudoterminal on Linux.
# A PTY is not a USB CDC device; this checks OS serial I/O only.
import sys
serial.Serial=real_serial
if sys.platform.startswith("linux"):
    import os,pty,select
    master,slave=pty.openpty()
    link=None
    try:
        link=SerialLink(os.ttyname(slave), require_dtr_session=False)
        os.write(master,FRAME[:3])
        time.sleep(.01)
        os.write(master,FRAME[3:]+FRAME)
        check(wait_for(lambda:link.rx_frames==2),"real PTY split/coalesced receive")
        link.send(FRAME)
        got=bytearray()
        deadline=time.monotonic()+1
        while len(got)<len(FRAME) and time.monotonic()<deadline:
            if select.select([master],[],[],.05)[0]:
                got.extend(os.read(master,4096))
        check(bytes(got)==FRAME,"real PTY exact write")
        os.close(master);master=None
        check(wait_for(lambda:not link.is_open),"real PTY peer loss")
        check(link.latest(ID_LEADER_UP) is None and rejected(lambda:link.send(FRAME)),
              "real PTY peer loss clears cache and rejects TX")
        print("real Linux pyserial PTY: PASS")
    finally:
        if link is not None: link.close()
        if master is not None: os.close(master)
        os.close(slave)

print(f"serial transport: {checks} checks passed; failures={errors}")
assert not errors,errors
