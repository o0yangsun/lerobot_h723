"""Hardware-free wire contract checks for the current H723 firmware."""
import struct
import sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
from lerobot_arm_h723.frame import (
    build_frame, FrameParser, decode_follower_uplink, decode_leader_uplink,
    encode_leader_target, encode_leader_beep, encode_follower_target,
    gripper_mode_to_wire,
)

def main():
    pos = [1000, -2000, 3000, -4000, 5000, -6000]
    vel = [-100, 200, -300, 400, -500, 600]
    legacy = struct.pack("<12i3B", *pos, *vel, 1, 1, 0)
    extended = legacy + struct.pack("<2i", -12345, 6789)
    for payload in (legacy, extended):
        frame = build_frame(0x20, payload)
        assert len(frame) == len(payload) + 6
        parser = FrameParser()
        assert parser.feed(frame[:13]) + parser.feed(frame[13:]) == [(0x20, payload)]
        up = decode_follower_uplink(payload)
        assert up.joint_rad == [x / 10000 for x in pos]
        assert up.joint_vel_rad_s == [x / 10000 for x in vel]
        assert up.gripper_state == 1 and up.auo_ctrl_mode == 0
        assert up.gripper_pos_rad == (-1.2345 if len(payload) == 59 else None)
        assert up.gripper_tor_nm == (0.6789 if len(payload) == 59 else None)
    for n in (0, 50, 52, 58, 60):
        try:
            decode_follower_uplink(bytes(n))
        except ValueError:
            pass
        else:
            raise AssertionError(f"Accepted invalid follower length {n}")
    angles = pos + [7000]
    leader = struct.pack("<7iB", *angles, 1)
    assert decode_leader_uplink(leader).joint_rad == [x / 10000 for x in angles]
    assert encode_leader_target([x / 10000 for x in angles]) == leader
    assert len(build_frame(0x60, leader)) == 35
    assert encode_leader_beep(1, 2, 0) == bytes([1, 2, 0])
    assert gripper_mode_to_wire(0) == 40 and gripper_mode_to_wire(1) == -40
    for cmd in (-100, -40, 0, 40, 100):
        payload = encode_follower_target([x / 10000 for x in pos], gripper=cmd)
        assert payload == struct.pack("<6ibBB", *pos, cmd, 1, 0)
        assert len(build_frame(0x21, payload)) == 33
    for fn, args in (
        (decode_leader_uplink, (bytes(26),)),
        (encode_leader_target, ([0.0] * 5,)),
        (encode_follower_target, ([0.0] * 7,)),
        (encode_follower_target, ([0.0] * 6, 101)),
        (encode_follower_target, ([0.0] * 6, -101)),
        (encode_follower_target, ([0.0] * 6, 0.5)),
    ):
        try:
            fn(*args)
        except ValueError:
            pass
        else:
            raise AssertionError(f"{fn.__name__} accepted invalid input")
    print("Current wire contract checks passed (Python only; no hardware).")

if __name__ == "__main__":
    main()
