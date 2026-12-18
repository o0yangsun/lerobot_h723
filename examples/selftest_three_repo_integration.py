"""Pinned three-repo host integration. No USB, hardware, or production task execution."""
import ast
import ctypes as C
import math
from pathlib import Path
import subprocess
import sys
import tempfile
import time
import random
import struct

from _fake_lerobot import stage_fake_lerobot
stage_fake_lerobot()
from lerobot_arm_h723 import frame as F
from lerobot_arm_h723.arm_h723_leader import ArmH723Leader, ArmH723LeaderConfig
from lerobot_arm_h723.arm_h723_follower import ArmH723Follower, ArmH723FollowerConfig
from lerobot.utils.errors import DeviceNotConnectedError

CAR_SHA="5752bfb3c5aef1bb400ff7eab5bd0163f36ed786"
LEADER_SHA="18a3e885fb014a6a73af05ae6b5c59cbbc2aef5d"
car,leader=map(Path,sys.argv[1:3])
for path,sha in ((car,CAR_SHA),(leader,LEADER_SHA)):
    actual=subprocess.check_output(["git","-C",str(path),"rev-parse","HEAD"],text=True).strip()
    assert actual==sha,(path,actual,sha)

def preamble(path):
    tree=ast.parse(path.read_text())
    return next(ast.literal_eval(n.value) for n in tree.body if isinstance(n,ast.Assign)
                and any(isinstance(t,ast.Name) and t.id=="preamble" for t in n.targets))
def extract(source,sig):
    start=source.index(sig+"\n{") if sig+"\n{" in source else source.index(sig+" {")
    return source[start:source.index("\n}",start)+2]
def compile_lib(root,name,source,includes):
    c=root/(name+".c"); so=root/(name+".so")
    c.write_text(source)
    subprocess.run(["cc","-std=c11","-Wall","-Wextra","-Werror","-pedantic",
                    "-shared","-fPIC","-fsanitize=undefined","-fno-sanitize-recover=all",
                    "-I",str(includes),str(c),"-o",str(so),"-lm"],check=True)
    return C.CDLL(str(so))
car_dir=car/"review/watchdog"
leader_dir=leader/"review/wire"
cs=(car/"USER/Task/Transmission/transmission_task.c").read_text()
ls=(leader/"User/Module/Usb_Pc/usb_pc_link.c").read_text()
car_src=preamble(car_dir/"test_wire_receiver.py")+r"""
#define MAX_USB_BUF_LEN 256
#define USB_ARM_JOINTS_DATA_LEN 59
#define USB_ARM_JOINTS_POS_DATA_LEN 24
#define USB_ARM_JOINTS_VEL_DATA_LEN 24
#define USB_ARM_JOINTS_GRIPPER_DATA_LEN 8
#define ARM_JOINTS_BUF_LEN 65
#define USBD_OK 0
static uint8_t usb_txbuffer[256], out[256];
static size_t outlen;
static struct { struct {float pos_rad,vel_rad_s;} joint[6];
 int8_t gripper_state,auto_ctrl_mode; float gripper_pos_rad,gripper_tor_nm;
} transmission_subscribe_arm_feedback_data;
static int CDC_Transmit_HS(uint8_t *p,uint16_t n) {memcpy(out,p,n);outlen=n;return USBD_OK;}
"""+ "\n".join(extract(cs,s) for s in (
"void set_data(uint8_t rx_byte)","static int32_t arm_read_i32_le(const uint8_t *p)",
"void uppack_pc_cmd_arm_data(void)","void UnpackPCData(void)","void ArmJointDataPack(void)"))+r"""
static pc_rx_review rx;
static unsigned count;
static void sink(const uint8_t *p,size_t n) {
 memcpy(USB_Received_Data,p,n); USB_Received_Len=n; UnpackPCData(); ++count;
}
void car_init(void) {pc_rx_init(&rx,200);count=0;pc_rx_rearm(&rx,1);}
void car_feed(uint32_t t,uint32_t epoch,int fresh,const uint8_t *p,size_t n) {
 pc_rx_feed(&rx,t,epoch,fresh!=0,p,n,sink);
}
void car_poll(uint32_t t) {pc_rx_poll(&rx,t);}
void car_rearm(uint32_t epoch) {pc_rx_rearm(&rx,epoch);}
void car_disconnect(void) {pc_rx_disconnect(&rx);}
int car_held(uint8_t *p) {return pc_rx_held(&rx,p);}
unsigned car_count(void) {return count;}
void car_read(float *p,int *tail) {
 for(int i=0;i<6;i++) p[i]=receive_pc_cmd_arm_msg_data.joint_pos[i];
 tail[0]=receive_pc_cmd_arm_msg_data.gripper_torque_cmd;
 tail[1]=receive_pc_cmd_arm_msg_data.control_state;
 tail[2]=receive_pc_cmd_arm_msg_data.pc_ctrl_process_state;
}
size_t car_report(const float *p,const float *v,float grip,float torque,int state,int mode,uint8_t *b) {
 for(int i=0;i<6;i++){
 transmission_subscribe_arm_feedback_data.joint[i].pos_rad=p[i];
 transmission_subscribe_arm_feedback_data.joint[i].vel_rad_s=v[i];}
 transmission_subscribe_arm_feedback_data.gripper_pos_rad=grip;
 transmission_subscribe_arm_feedback_data.gripper_tor_nm=torque;
 transmission_subscribe_arm_feedback_data.gripper_state=(int8_t)state;
 transmission_subscribe_arm_feedback_data.auto_ctrl_mode=(int8_t)mode;
 ArmJointDataPack();memcpy(b,out,outlen);return outlen;
}
"""
leader_src=preamble(leader_dir/"test_leader_receiver.py")+r"""
#define USB_PC_ID_ARM_UP 0x60
#define USB_PC_UP_DATA_LEN 29
#define USB_PC_UP_FRAME_LEN 35
#define USB_PC_DEG2RAD 0.017453292519943295f
#define USB_PC_REPORT_CLAMP_IDX (STS3215_NUM-1)
#define USBD_OK 0
static uint8_t s_txbuf[35],out[35],sts3215_locked;
static unsigned usb_pc_tx_cnt,usb_pc_tx_busy_cnt;
static struct {float total_angle;} sts3215_encoder[7];
static float usb_pc_soft_min_deg[7]={-87,-167,3,-177,-22,-177,-90};
static float usb_pc_soft_max_deg[7]={87,-3,177,177,87,177,90};
static int CDC_Transmit_HS(uint8_t *p,uint16_t n) {memcpy(out,p,n);return USBD_OK;}
"""+ "\n".join(extract(ls,s) for s in (
"static void usb_pc_put_check(uint8_t *b, uint8_t dlen)",
"static uint8_t usb_pc_check_ok(const uint8_t *b, uint8_t dlen)",
"static float report_soft_deg(uint8_t i, float deg)",
"static void usb_pc_send_report(void)","static void usb_pc_handle_rx(void)"))+r"""
static leader_stream stream;
static void sink(const uint8_t *p,unsigned n) {
 memcpy(USB_Received_Data,p,n);USB_Received_Len=n;USB_Data_Ready_Flag=1;usb_pc_handle_rx();
}
void leader_reset(void) {leader_stream_reset(&stream);s_last_target_ms=0;usb_pc_target_flag=0;}
void leader_feed(uint32_t t,const uint8_t *p,size_t n) {tick=t;leader_stream_feed(&stream,p,n,sink);}
uint32_t leader_tick(void) {return s_last_target_ms;}
int leader_flag(void) {return usb_pc_target_flag;}
void leader_read(float *p) {memcpy(p,usb_pc_target_deg,sizeof usb_pc_target_deg);}
size_t leader_report(const float *p,int locked,uint8_t *b) {
 for(int i=0;i<7;i++) sts3215_encoder[i].total_angle=p[i];
 sts3215_locked=(uint8_t)locked;usb_pc_send_report();memcpy(b,out,35);return 35;
}
"""
# Compare pure candidate decode to the actual Python encoded values
# and the extracted C receivers, without invoking control side effects.
candidate_src=r"""
#include "command_candidate_review.h"
int candidate_read(const uint8_t *p,size_t n,int32_t *angles,int *tail) {
    command_candidate c={0};
    if(!cand_decode(p,n,&c))return 0;
    for(unsigned i=0;i<7;i++)angles[i]=c.angle[i];
    tail[0]=c.kind;tail[1]=c.effort;tail[2]=c.control;tail[3]=c.process;
    tail[4]=c.flag;tail[5]=c.code;tail[6]=c.repeat;tail[7]=c.drive;
    return 1;
}
"""
car_src+=candidate_src
leader_src+=candidate_src
pipeline_src=r"""
#include "rx_pipeline_review.h"
static pipe_review pipeline;
static pipe_work work;
void pipeline_start(int vehicle) {pipe_init(&pipeline,vehicle!=0,20);pipe_rearm(&pipeline,1);}
int pipeline_ingest(uint32_t epoch,uint32_t tick,uint32_t now,const uint8_t *bytes,size_t n) {
 if(!n)return 1;
 if(!pipe_push(&pipeline,epoch,tick,bytes,n)||!pipe_take(&pipeline,now,&work))return 0;
 pipe_parse(&work);return pipe_commit(&pipeline,now,&work);
}
void pipeline_poll(uint32_t now){pipe_poll(&pipeline,now);}
int pipeline_rearm(uint32_t epoch){return pipe_rearm(&pipeline,epoch);}
size_t pipeline_target(uint8_t *out){
 if(!pipeline.has_target)return 0;
 memcpy(out,pipeline.target.bytes,pipeline.target.len);return pipeline.target.len;
}
unsigned pipeline_requests(void){return (unsigned)pipeline.count;}
"""
car_src+=pipeline_src
leader_src+=pipeline_src
U8=C.c_uint8
def buf(b): return (U8*len(b)).from_buffer_copy(b)
def floats(v): return (C.c_float*len(v))(*v)
def parse(wire,nid,length):
    assert len(wire)==length
    frames=F.FrameParser().feed(wire)
    assert len(frames)==1 and frames[0][0]==nid
    return frames[0][1]
def near(a,b,tol=.00015): assert abs(a-b)<=tol,(a,b,tol)
def all_near(a,b,tol=.00015):
    assert len(a)==len(b)
    for x,y in zip(a,b): near(x,y,tol)
class Link:
    is_open=True
    def __init__(self,nid,payload):
        self.nid=nid;self.payload=payload;self.ts=time.perf_counter();self.written=[]
    def latest(self,nid): return (self.ts,self.payload) if nid==self.nid else None
    def send(self,b): self.written.append(b)
    def close(self): self.is_open=False

with tempfile.TemporaryDirectory() as d:
    a=compile_lib(Path(d),"vehicle",car_src,car_dir)
    b=compile_lib(Path(d),"leader",leader_src,leader_dir)
    a.car_report.argtypes=[C.POINTER(C.c_float),C.POINTER(C.c_float),C.c_float,C.c_float,C.c_int,C.c_int,C.POINTER(U8)]
    a.car_report.restype=C.c_size_t
    b.leader_report.argtypes=[C.POINTER(C.c_float),C.c_int,C.POINTER(U8)]
    b.leader_report.restype=C.c_size_t
    a.car_feed.argtypes=[C.c_uint32,C.c_uint32,C.c_int,C.POINTER(U8),C.c_size_t]
    b.leader_feed.argtypes=[C.c_uint32,C.POINTER(U8),C.c_size_t]
    a.car_read.argtypes=[C.POINTER(C.c_float),C.POINTER(C.c_int)]
    b.leader_read.argtypes=[C.POINTER(C.c_float)]
    a.car_held.argtypes=[C.POINTER(U8)]
    def car_report(pos,vel,grip,torque,state,mode):
        out=(U8*65)(); n=a.car_report(floats(pos),floats(vel),grip,torque,state,mode,out)
        return bytes(out[:n])
    def leader_report(angles,locked):
        out=(U8*35)();n=b.leader_report(floats(angles),locked,out)
        return bytes(out[:n])
    def car_feed(t,epoch,frame,fresh=True):
        a.car_feed(t,epoch,int(fresh),buf(frame),len(frame))
    def leader_feed(t,frame): b.leader_feed(t,buf(frame),len(frame))
    def held():
        out=(U8*33)()
        return bytes(out) if a.car_held(out) else None
    def read_car():
        p=(C.c_float*6)();t=(C.c_int*3)();a.car_read(p,t)
        return list(p),list(t)
    def read_leader():
        p=(C.c_float*7)();b.leader_read(p);return list(p)

    def candidate(lib,wire):
        lib.candidate_read.argtypes=[C.POINTER(U8),C.c_size_t,C.POINTER(C.c_int32),C.POINTER(C.c_int)]
        p=(C.c_int32*7)(); t=(C.c_int*8)()
        assert lib.candidate_read(buf(wire),len(wire),p,t)==1
        return list(p),list(t)
    # C-produced uplinks -> actual Python parsers. Values are test fixtures.
    rng=random.Random(723)
    for i in range(128):
        pos=[rng.uniform(-2,2) for _ in range(6)]
        vel=[rng.uniform(-3,3) for _ in range(6)]
        gp,gt=rng.uniform(-1,1),rng.uniform(-1,1)
        up=F.decode_follower_uplink(parse(car_report(pos,vel,gp,gt,i%2,i%3),F.ID_FOLLOWER_UP,65))
        all_near(up.joint_rad,pos);all_near(up.joint_vel_rad_s,vel)
        near(up.gripper_pos_rad,gp);near(up.gripper_tor_nm,gt)
        assert up.gripper_state==i%2 and up.auo_ctrl_mode==i%3
        angles=[rng.uniform(-200,200) for _ in range(7)]
        lp=F.decode_leader_uplink(parse(leader_report(angles,i%2),F.ID_LEADER_UP,35))
        all_near(lp.joint_rad,[math.radians(v) for v in angles[:6]]+[math.radians(max(-90,min(90,angles[6])))])
        assert lp.locked==i%2
    print("C uplink -> Python: 128 vehicle + 128 leader reports PASS")
    # Python-produced downlinks -> real C parsers via isolated adapters.
    for i in range(128):
        p=[rng.uniform(-2,2) for _ in range(6)]
        effort=rng.randint(-100,100); ctrl=1; proc=i%2
        frame=F.build_frame(F.ID_FOLLOWER_TARGET,F.encode_follower_target(p,effort,ctrl,proc))
        raw,ct=candidate(a,frame)
        assert raw[:6]==list(struct.unpack('<6i',frame[4:28])) and ct[:4]==[0,effort,ctrl,proc]
        a.car_init()
        split=i%34
        car_feed(1,1,frame[:split]);car_feed(2,1,frame[split:])
        got,tail=read_car()
        all_near(got,p,.000051);assert tail==[effort,ctrl,proc] and a.car_count()==1 and held()==frame
        p=[rng.uniform(-1,1) for _ in range(7)]
        frame=F.build_frame(F.ID_LEADER_TARGET,F.encode_leader_target(p,1))
        raw,ct=candidate(b,frame)
        assert raw==list(struct.unpack('<7i',frame[4:32])) and ct[0]==1 and ct[4]==1
        b.leader_reset()
        split=i%36
        leader_feed(1,frame[:split]);leader_feed(2,frame[split:])
        all_near(read_leader(),[math.degrees(v) for v in p],.003)
        assert b.leader_flag()==1 and b.leader_tick() in (1,2)
    print("Python downlink -> C: 128 vehicle + 128 leader targets PASS")
    print("Pure candidate vs Python wire and actual C receiver: 256 targets PASS")
    # Actual device classes, not a replacement mapper. Current C reports
    # enter Python; Python outputs enter actual C receiver with adapter.
    for mode,angle,expected in (("binary",30,-40),("binary",0,40),
                                ("torque",-90,-100),("torque",0,0),("torque",90,100)):
        lp=parse(leader_report([10,-20,30,40,5,-10,angle],1),F.ID_LEADER_UP,35)
        fp=parse(car_report([.1,-.2,.3,.4,.5,.6],[0]*6,.2,-.3,0,0),F.ID_FOLLOWER_UP,65)
        l=ArmH723Leader(ArmH723LeaderConfig(port="NONE",gripper_control=mode,
                    gripper_threshold_rad=.2,gripper_center_rad=0,gripper_deadband_rad=.1,
                    gripper_full_scale_rad=1.0,gripper_torque_sign=1))
        r=ArmH723Follower(ArmH723FollowerConfig(port="NONE",use_gripper=True,
                    gripper_control=mode,gripper_binary_level=40))
        ll=Link(F.ID_LEADER_UP,lp);fl=Link(F.ID_FOLLOWER_UP,fp)
        l.link=ll;r.link=fl
        obs=r.get_observation();action=l.get_action();r.send_action(action)
        frame=fl.written[-1]
        a.car_init();car_feed(1,1,frame)
        got,tail=read_car()
        all_near(got,[action[f"joint_{j}.pos"] for j in range(1,7)],.000051)
        assert tail[0]==expected,(mode,angle,tail)
        assert held()==frame
        # Reverse target with raw seventh channel; not normalized gripper.
        l.send_feedback(action)
        reverse=ll.written[-1];b.leader_reset();leader_feed(1,reverse)
        all_near(read_leader(),[math.degrees(x) for x in F.decode_leader_uplink(lp).joint_rad],.003)
        # Upstream loss must not produce a new vehicle frame.
        ll.ts-=10
        try: r.send_action(l.get_action())
        except DeviceNotConnectedError: pass
        else: raise AssertionError("stale leader action forwarded")
        assert len(fl.written)==1
        a.car_poll(201);assert held()==frame
        car_feed(202,1,frame);assert a.car_count()==1
        a.car_rearm(2)
        car_feed(203,1,frame);assert a.car_count()==1
        car_feed(204,2,frame,False);assert a.car_count()==1
        # New epoch still preserves prior command until a valid fresh frame.
        assert held()==frame
        bad=bytearray(frame);bad[-1]^=1
        car_feed(205,2,bad);assert a.car_count()==1 and held()==frame
        # A different fresh frame must actually replace the entire cache.
        replacement=F.build_frame(F.ID_FOLLOWER_TARGET,F.encode_follower_target([.2,-.3,.4,-.5,.6,-.7],-expected,1,1))
        car_feed(206,2,replacement);assert a.car_count()==2 and held()==replacement
        pos,tail=read_car()
        all_near(pos,[.2,-.3,.4,-.5,.6,-.7],.000051)
        assert tail==[-expected,1,1]
        a.car_disconnect();assert held()==replacement
        r.disconnect();assert len(fl.written)==1
    print("C report -> Python device classes -> C receivers: 5 mode cases, reverse + loss/epoch/held PASS")
    # Compose the separate host authority model with the C receiver using
    # trusted, synthetic metadata. No real session or authority transport.
    sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
    from review.authority_model import Gate,State
    g=Gate(10,5,8)
    a.car_init()
    def sample(t,epoch,source,seq=0):
        return g.feedback(t,epoch,source,seq,t,fresh_event=True,valid=True)
    def dispatch(t,epoch,seq,issued,packet,mode="teleop",valid=True):
        ok=g.action(t,epoch,mode,seq,issued,packet,validated=valid)
        if ok: car_feed(t,epoch,packet)
        return ok
    assert g.connect(0,1)
    assert sample(0,1,"leader") and sample(0,1,"follower")
    assert not dispatch(0,1,0,0,frame)
    assert g.authorize(1,1,"teleop",approved=True,transition_verified=True)
    assert dispatch(1,1,0,1,frame) and held()==frame and g.held==frame
    assert not dispatch(2,1,0,2,replacement)
    assert not dispatch(2,1,1,2,replacement,mode="policy")
    assert not dispatch(6,1,1,1,replacement)
    g.poll(10);a.car_poll(201)
    assert g.state is State.FAULT_LATCHED and held()==frame and g.held==frame
    assert g.begin_recovery(202,2)
    a.car_rearm(2)
    assert not dispatch(202,2,0,202,replacement)
    assert sample(202,2,"leader") and sample(202,2,"follower")
    assert not g.authorize(202,2,"teleop",approved=True,transition_verified=False)
    assert g.authorize(203,2,"teleop",approved=True,transition_verified=True)
    assert not dispatch(203,1,1,203,replacement)
    assert not dispatch(203,2,1,202,replacement)
    assert a.car_count()==1 and held()==frame and g.held==frame
    assert dispatch(204,2,0,204,replacement)
    assert a.car_count()==2 and held()==replacement and g.held==replacement
    print("Isolated authority -> C watchdog adapter: held bytes and fresh authorized replacement PASS")
    # Actual Python frame -> detached C pipeline -> model-local retained bytes.
    for lib,role,packet in ((a,1,frame),(b,0,reverse)):
        lib.pipeline_ingest.argtypes=[C.c_uint32,C.c_uint32,C.c_uint32,C.POINTER(U8),C.c_size_t]
        lib.pipeline_target.argtypes=[C.POINTER(U8)]
        lib.pipeline_target.restype=C.c_size_t
        def receive(ep,t,now,raw):
            return lib.pipeline_ingest(ep,t,now,buf(raw),len(raw))
        def current():
            raw=(U8*35)();n=lib.pipeline_target(raw)
            return bytes(raw[:n])
        for split in range(len(packet)+1):
            lib.pipeline_start(role)
            assert receive(1,1,1,packet[:split])
            assert receive(1,2,2,packet[split:]) and current()==packet
            lib.pipeline_poll(22)
            assert current()==packet and not receive(1,22,22,packet)
            assert lib.pipeline_rearm(2)
            assert not receive(1,23,23,packet) and current()==packet
            newpacket=replacement if role else reverse
            assert receive(2,23,23,newpacket) and current()==newpacket
    print("Python wire -> transactional C pipeline: 70 split boundaries and retained/rearm bytes PASS")
print("Pinned three-repository integration: PASS")
