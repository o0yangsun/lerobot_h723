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
