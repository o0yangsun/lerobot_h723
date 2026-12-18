"""Four-repository host compatibility evidence; no ROS nodes or serial opened."""
import ast,copy,ctypes as C,contextlib,io,math,random,struct,subprocess,sys,tempfile,types
from pathlib import Path
from _fake_lerobot import stage_fake_lerobot
stage_fake_lerobot()
from lerobot_arm_h723 import frame as F
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from review.shared_source_boundary import Boundary,classify

upper,vehicle=map(Path,sys.argv[1:3])
for path,sha in ((upper,"a6c3823113e779410baf28fb04abbbf77cc2a526"),
                 (vehicle,"fe41b94880f46083fd47309a497d3501d8011c58")):
    assert subprocess.check_output(["git","-C",str(path),"rev-parse","HEAD"],text=True).strip()==sha
sys.path.insert(0,str(upper/"src/rm_communication/bubble_protocol"))
from bubble_protocol import hardware as H
from bubble_protocol import protocol as P
# Bind actual sender methods without calling serial.Serial.__init__.
sender=types.SimpleNamespace()
for name in ("init_protocol","setFrameData","send_data","onboard_data_analysis"):
    setattr(sender,name,types.MethodType(getattr(H.RobotSerial,name),sender))
sender.init_protocol("engineer")
sender.status=copy.deepcopy(P.STATUS);sender.serial_done=True;sender.realtime_pub={}
def send(name,values):
    sender.send_data(name,values)
    return bytes(sender.tx_buffer.get_nowait())
# Execute the actual dispatch methods extracted from the ROS class.
# Annotation stubs only; no replacement callback implementations.
src=upper/"src/rm_communication/bubble_protocol/bubble_protocol/dispatch.py"
tree=ast.parse(src.read_text())
cls=next(n for n in tree.body if isinstance(n,ast.ClassDef) and n.name=="RobotAPI")
names=("ex_chassis_callback","ex_voice_control_callback","ex_keyboard_data_callback","ex_joint_state_sub_from_moveit2_callback")
module=ast.Module(body=[n for n in cls.body if isinstance(n,ast.FunctionDef) and n.name in names],type_ignores=[])
env={n:object for n in ("Twist","VoiceControl","UInt16","ArmCtrlData")}
exec(compile(module,str(src),"exec"),env)
api=types.SimpleNamespace(robot_serial=sender)
def callback(name,msg):
    with contextlib.redirect_stdout(io.StringIO()): env[name](api,msg)
    return bytes(sender.tx_buffer.get_nowait())
def ns(**kw):return types.SimpleNamespace(**kw)
def wire(nid,payload):return F.build_frame(nid,payload)
rng=random.Random(723)
for i in range(64):
    # Exactly representable fixtures avoid rounding ambiguity.
    v=[rng.randint(-64,64)/16 for _ in range(6)]
    nav=callback(names[0],ns(linear=ns(x=v[0],y=v[1],z=v[2]),angular=ns(x=v[3],y=v[4],z=v[5])))
    exp=[int(x*10000) for x in (v[0],-v[1],v[2],v[3],v[4],-v[5])]
    assert nav==wire(0x12,struct.pack("<6i",*exp))
    assert classify("engineer_legacy",nav).values==tuple(exp)
    voice=callback(names[1],ns(vx=v[0],vy=v[1],vw=v[2]))
    assert voice==wire(0x38,struct.pack("<3i",*(int(x*10000) for x in v[:3])))
    key=rng.randrange(65536)
    keyboard=callback(names[2],ns(data=key))
    assert keyboard==wire(0x14,struct.pack("<H",key))
    arm=callback(names[3],ns(**{f"joint{j+1}_position":v[j] for j in range(6)},
                            gripper_ctrl=i%2,auto_state=1,arm_ctrl_process_state=0))
    assert arm==wire(0x21,F.encode_follower_target(v,i%2,1,0))
    assert classify("engineer_legacy",arm).domain=="legacy_arm"
    assert classify("vla",arm).domain=="vla_arm"
print("actual EnginerrUp callback + encoder: 256 wire vectors PASS")
# Legacy and current feedback actually enter upstream decoder.
old=struct.pack("<12i",*range(12))+bytes([0,1,0])
new=old+struct.pack("<2i",1234,-4321)
sender.onboard_data_analysis(wire(0x20,old))
assert sender.status["joint_state_sub_from_mcu"]["joint6_position"][P.IDX_VAL]==5/10000
saved=copy.deepcopy(sender.status)
try:sender.onboard_data_analysis(wire(0x20,new))
except struct.error:assert sender.status==saved
else:raise AssertionError("59-byte report unexpectedly accepted")
assert F.decode_follower_uplink(old).gripper_pos_rad is None
assert F.decode_follower_uplink(new).gripper_tor_nm==-0.4321
print("actual EnginerrUp decoder: 51 accepted; 59 struct.error reproduced; LeRobot both PASS")
# Same wire bytes mean different semantics; source metadata is essential.
same=send("joint_cmd_from_moveit2",[0]*6+[1,1,0])
assert same==wire(0x21,F.encode_follower_target([0.0]*6,1,1,0))
g=Boundary(10)
def route(packet,**kw):
    args=dict(epoch=1,source="ros",seq=0,received=1,now=1,fresh=True);args.update(kw)
    return g.route(packet,**args)
assert route(same,received=0,now=0) is None
assert not g.grant(1,"ros","engineer_legacy",0,approved=False,transition_verified=True)
assert g.grant(1,"ros","engineer_legacy",0,approved=True,transition_verified=True)
assert not g.grant(2,"vla","vla",0,approved=True,transition_verified=True)
assert route(nav).domain=="navigation"
assert route(keyboard,seq=1).domain=="keyboard"
assert route(voice,seq=2).domain=="voice"
assert route(same,seq=3).domain=="legacy_arm"
assert route(same,seq=3) is None
assert route(same,seq=4,source="vla") is None
assert route(same,seq=4,fresh=False) is None
assert route(same,seq=4,now=11) is None
g.revoke()
assert route(same,seq=5,now=11) is None
assert not g.grant(1,"vla","vla",11,approved=True,transition_verified=True)
assert not g.grant(2,"vla","vla",11,approved=True,transition_verified=False)
assert g.grant(2,"vla","vla",11,approved=True,transition_verified=True)
def vla(packet,seq,**kw):
    args=dict(epoch=2,source="vla",seq=seq,received=12,now=12,fresh=True);args.update(kw)
    return g.route(packet,**args)
assert vla(same,0,epoch=1) is None
assert vla(same,0,source="ros") is None
assert vla(same,0,received=10) is None
assert vla(nav,0) is None and vla(keyboard,1) is None and vla(voice,2) is None
assert vla(same,3).domain=="vla_arm"
effort=wire(0x21,F.encode_follower_target([0.0]*6,-40,1,0))
assert vla(effort,4).values[6]==-40
assert classify("engineer_legacy",effort) is None
bad=bytearray(effort);bad[-1]^=1
assert vla(bytes(bad),5) is None and vla(effort,5) is None
for profile in ("engineer_legacy","vla"):
    for packet in (wire(0x12,bytes(12)),wire(0x38,bytes(24)),wire(0x14,b"x"),wire(0x21,bytes(26))):
        assert classify(profile,packet) is None
print("shared source boundary: explicit profile, wrong source/epoch, replay/age, invalid length PASS")

# Actual firmware scalar decoders, with sender-generated positive fixtures.
# Negative signed shifts are tested separately with UBSan; no motor code.
s=(vehicle/"USER/Task/Transmission/transmission_task.c").read_text()
def extract(sig):
    i=s.index(sig+"\n{");return s[i:s.index("\n}",i)+2]
c=r"""
#include <stdint.h>
#include <stdio.h>
#include <string.h>
static uint8_t Rx_data[80];
static struct {float vx,vy,vw;} receive_pc_cmd_chassis_data,receive_pc_cmd_voice_control_data;
static uint16_t receive_pc_keyboard_data;
"""+"\n".join(extract(f"void {name}(void)") for name in (
    "uppack_pc_cmd_chassis_data","uppack_pc_cmd_voice_control","uppack_keyboard_data"))+r"""
void read_wire(const uint8_t *p,unsigned n,float *out) {
    memset(Rx_data,0,sizeof Rx_data);memcpy(Rx_data,p,n);
    if(p[2]==0x12){uppack_pc_cmd_chassis_data();out[0]=receive_pc_cmd_chassis_data.vx;out[1]=receive_pc_cmd_chassis_data.vy;out[2]=receive_pc_cmd_chassis_data.vw;}
    else if(p[2]==0x38){uppack_pc_cmd_voice_control();out[0]=receive_pc_cmd_voice_control_data.vx;out[1]=receive_pc_cmd_voice_control_data.vy;out[2]=receive_pc_cmd_voice_control_data.vw;}
    else{uppack_keyboard_data();out[0]=receive_pc_keyboard_data;}
}
int main(void){uint8_t bad[30]={255,5,18,24,255,255,255,255};float out[3];read_wire(bad,30,out);return 0;}
"""
with tempfile.TemporaryDirectory() as d:
    p=Path(d)/"t.c";p.write_text(c);lib=Path(d)/"t.so";exe=Path(d)/"t"
    flags=["cc","-std=c11","-Wall","-Wextra","-Werror","-pedantic","-fsanitize=undefined","-fno-sanitize-recover=all"]
    subprocess.run(flags+["-shared","-fPIC",str(p),"-o",str(lib)],check=True)
    driver=C.CDLL(str(lib));driver.read_wire.argtypes=[C.POINTER(C.c_uint8),C.c_uint,C.POINTER(C.c_float)]
    def read(packet):
        out=(C.c_float*3)();driver.read_wire((C.c_uint8*len(packet)).from_buffer_copy(packet),len(packet),out);return list(out)
    for i in range(1,33):
        values=[i/16,(i+1)/16,0,0,0,(i+2)/16]
        nav=send("chassis_ctrl",values)
        assert all(abs(x-y)<1e-5 for x,y in zip(read(nav),[values[0],values[1],values[5]]))
        voice=send("voice_control",values[:2]+[values[5]])
        got=read(voice)
        assert abs(got[0]-values[0])<1e-5 and abs(got[1]-values[1])<1e-5 and got[2]==0
        key=send("keyboard_data",[i*1000]);assert read(key)[0]==i*1000
    subprocess.run(flags+[str(p),"-o",str(exe)],check=True)
    result=subprocess.run([str(exe)],capture_output=True,text=True)
    assert result.returncode!=0 and "left shift" in result.stderr,result.stderr
print("actual firmware C: 32 navigation + 32 keyboard PASS; 32 voice vw mismatches reproduced")
print("actual firmware C negative navigation signed shift: UBSan reproduced")
print("EnginerrUp shared-endpoint compatibility review: PASS (known incompatibilities reproduced, not fixed)")
