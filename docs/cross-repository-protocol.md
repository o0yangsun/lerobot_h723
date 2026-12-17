# Cross-repository protocol audit

Static source review, not hardware validation.

Sources:
- [Python frame.py](https://github.com/o0yangsun/lerobot_h723/blob/docs/open-source-readiness/src/lerobot_arm_h723/frame.py), blob 996b227cc9630548f5d47600a1688303df437566.
- [Leader header](https://github.com/o0yangsun/UserController/blob/vla/User/Module/Usb_Pc/usb_pc_link.h), blob 8f233a29f7dc4c82205c284dc153437ddde4a48a.
- [Follower transmission](https://github.com/o0yangsun/Engineering_Robot_H723_/blob/vla/USER/Task/Transmission/transmission_task.c), blob 37df2c7e3583be4f832f18a83112b8aa940d9253.

| ID | Payload bytes | Contract |
|---|---:|---|
| 0x60 | 29 | Seven signed little-endian int32 angles scaled by 10000, lock byte |
| 0x61 | 29 | Seven angles and flag; verify sensor-only J7 exclusion |
| 0x62 / 0x63 | 1 | Torque request / hold request |
| 0x64 | 3 | Beep code, repeat, drive |
| 0x20 | 59 | Six positions, six velocities, three status bytes, signed int32 gripper position and torque scaled by 10000 |
| 0x21 | 27 | Six positions, signed normalized gripper command, control and process state |

## Release blockers
- Python 0x20 decoder interprets 59 bytes as seven joints. Explicitly distinguish 51-byte legacy and 59-byte extended six-axis layouts.
- Python follower sends legacy 0/1 gripper commands, whereas current firmware interprets signed normalized torque (-100 close, +100 open, 0 zero request). Do not automatically infer command semantics or switch to full force. Require explicit firmware profile and supervised validation.
- Check leader target channel count, sensor-only channel exclusion, torque ownership, watchdog behavior and control authority before motion.
- Zero command is not a certified emergency stop. Do not infer physical stopping from a timeout.

No firmware or runtime changes in this audit. Local LeRobot version and actual flashed revisions remain unknown.
