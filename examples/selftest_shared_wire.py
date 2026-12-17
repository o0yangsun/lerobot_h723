"""Fixed cross-repository vectors; no serial hardware."""
import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"src"))
from lerobot_arm_h723 import frame as f

def scaled(xs):
    return [x/10000 for x in xs]

for row in Path(__file__).with_name("wire_vectors.tsv").read_text().splitlines():
    name, hx, *values = row.split("\t")
    wire = bytes.fromhex(hx)
    v = list(map(int,values))
    nid, payload = wire[2], wire[4:-2]
    assert f.build_frame(nid,payload)==wire, name
    for split in range(len(wire)+1):
        parser=f.FrameParser()
        assert parser.feed(wire[:split])+parser.feed(wire[split:])==[(nid,payload)], (name,split)
    assert f.FrameParser().feed(wire+wire)==[(nid,payload)]*2
    bad=bytearray(wire); bad[-1]^=1
    assert f.FrameParser().feed(bad)==[]
    bad=bytearray(wire); bad[1]=6
    assert f.FrameParser().feed(bad)==[]
    assert f.FrameParser().feed(wire[:-1])==[]
    if name.startswith("target_"):
        assert f.encode_follower_target(scaled(v[:6]),v[6],v[7],v[8])==payload
    elif name=="leader_target":
        assert f.encode_leader_target(scaled(v[:7]),v[7])==payload
    elif name=="leader_up":
        up=f.decode_leader_uplink(payload)
        assert up.joint_rad==scaled(v[:7]) and up.locked==v[7]
    else:
        up=f.decode_follower_uplink(payload)
        assert up.joint_rad==scaled(v[:6]) and up.joint_vel_rad_s==scaled(v[6:12])
        assert up.gripper_state==v[12] and up.auo_ctrl_mode==v[14]
        assert (up.gripper_pos_rad,up.gripper_tor_nm)==(tuple(scaled(v[15:17])) if len(v)==17 else (None,None))
print("10 shared vectors passed, including every split offset")
