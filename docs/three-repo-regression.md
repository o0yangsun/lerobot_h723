# Three-repository regression baseline

Source blobs inspected:
- UserController/vla User/Module/Usb_Pc/usb_pc_link.h: 8f233a29f7dc4c82205c284dc153437ddde4a48a
- Engineering_Robot_H723_/vla USER/Task/Transmission/transmission_task.c: 37df2c7e3583be4f832f18a83112b8aa940d9253
- Python frame.py: 2e7fb637a84d3cd7ccc6213fee56ce4708918940

Current payload lengths: leader 0x60/0x61 29, enable/hold 1, beep 3; follower 0x20 59, 0x21 27. Python retains legacy 25/51 compatibility. These are static source comparisons, not execution of the embedded parsers.

Independent watchdog review: https://github.com/o0yangsun/Engineering_Robot_H723_/pull/1
Host CI: https://github.com/o0yangsun/Engineering_Robot_H723_/actions/runs/50153580206
Python regression baseline: https://github.com/o0yangsun/lerobot_h723/actions/runs/50151122309

Integration gates: actual parser validation, receive-event provenance, transport epoch and cache invalidation, serialized ownership, target freshness and rearm semantics. No motor integration until load-support and gripper timeout policy are approved and validated. No firmware build, flash, or hardware tests performed.


## Host regression compatibility snapshot

These are exact review commits, not a released or flashed firmware combination.

| Component | Review branch | Tested or candidate revision | Evidence |
| --- | --- | --- | --- |
| Vehicle | review/pc-command-watchdog | d667ab1baa258fb5baa732f636fcd10388b3fc75 | [host CI](https://github.com/o0yangsun/Engineering_Robot_H723_/actions/runs/50157807658) |
| Leader | review/wire-regression | 40e7dd26009b71fc4cf636ad840e9091eb539e9c | [host CI](https://github.com/o0yangsun/UserController/actions/runs/50157830544) |
| Python | review/latest-protocol | 87687b84a68b2398b0b1d08139bd98ab910f2fad | [CI including actual LeRobot 0.7.1 CLI help](https://github.com/o0yangsun/lerobot_h723/actions/runs/50157315831) |
| Python offline pair preflight | review/latest-protocol | b4b3d49ea4fd50ba2831bc129e92d8a8db753623 | [CI record](https://github.com/o0yangsun/lerobot_h723/actions/runs/50158198413); inspect job results before claiming pass |

The shared wire fixture has Git blob SHA 7966e514e44efa90afebe52e2fe022592636b31f in all three repositories. Actual embedded parser functions are extracted and compiled on a Linux host with hardware stubs, strict warnings and UBSan. They are not full STM32 builds.

Both current CDC callbacks overwrite a single pending receive buffer when two packets arrive before consumption. Host-only snapshot queue models preserve separate payloads and invalidate queued events on overflow/reset. They do not establish ISR/task synchronization, event timestamps, real link-session identity or buffer sizing for production. Stream adapters are isolated and not installed in the USB execution path; the vehicle model covers arm ID 0x21 only, not all vehicle messages. The receiver-to-watchdog integration is a host experiment, not an active motor safety mechanism.

## Coordinate and unit contract

Python joint_1 through joint_6 correspond by index to the six arm channels. The vehicle command-to-motor sign sequence is -,+,+,-,+,- (smooth_motion_1 through smooth_motion_6); Python FOLLOWER_FEEDBACK_SIGN uses the same self-inverse sign sequence. This static comparison does not prove CAD axis or physical zero alignment. The seventh leader channel is an encoder, not a seventh driven arm joint; follower gripper wire command is signed normalized effort, not linear finger travel. Do not use the leader soft-limit table as the follower limit table.

Current vehicle target-frame limits in rad (DMmotor_task.h): J1 [-2.4,2.4], J2 [-2.1,0.05], J3 [-0.05,2.65], J4 [-3.14,3.14], J5 [-0.69813,0.69813], J6 [-1.57,1.57]. No motor limit has been changed. A supplied private visualization model was examined offline; raw URDF and display-time axis/limit corrections require a separate calibrated mapping before simulation or hardware deployment. No CAD data or mesh is included here.

## Offline startup and release gates

Use examples/preflight_pair.py with the same teleoperate config options to validate the pair without connecting devices. It uses the upstream configuration parser; it is not automatically invoked by unmodified lerobot-teleoperate or lerobot-record. Matching modes and binary threshold must be explicit. The earlier explicit import smoke test is separate from CLI discovery and preflight.

Python now rejects a missing explicit affine file and incomplete first joint action, reuses subsequent cached targets in follower coordinates without double mapping, and invalidates observation/command validity on new connections. Existing disconnect gripper policy, stale-feedback policy during an established session, and physical limits were not redefined.

Before motor integration:
- Decide and validate timeout behavior for load-bearing joints and gripper; never assume torque zero or indefinite holding is safe.
- Establish receive-event ownership, arrival timestamps, ISR/task synchronization, overflow and epoch handling; validate all vehicle IDs, not just arm frames.
- Define explicit rearm/authority policy and prevent pre-timeout targets from becoming live after reconnect.
- Verify actual firmware builds, hardware USB split/coalesced behavior, FreeRTOS scheduling, emergency stop, payload behavior, calibrated CAD axes and collisions.
- Pin the operator's installed LeRobot version/commit and test record/teleoperate integration with hardware only under supervised conditions.

No merge, flash or production deployment has been performed.
