# USB TX and command candidate review / 发送所有权与纯解析

Review only. No production C file, wire layout, motor parameter, authority or recovery policy changed.

## TX lifetime evidence

Both USB_DEVICE/App/usbd_cdc_if.c wrappers check TxState only after the caller has already built a report. Vehicle ArmJointDataPack clears/rebuilds usb_txbuffer; leader usb_pc_send_report rewrites s_txbuf. ST USBD_CDC_SetTxBuffer stores the pointer and length rather than copying the payload; USBD_CDC_TransmitPacket passes that pointer to USBD_LL_Transmit; HAL_PCD_EP_Transmit stores it in ep->xfer_buff. DataIn may send a zero-length packet before clearing TxState and calling TransmitCplt. The application completion callback currently ignores its arguments. A BUSY return therefore does not protect a previous buffer against caller mutation. The wrapper also dereferences pClassData without a null check; the class layer ignores the return from USBD_LL_Transmit. These are source-level findings, not a measured physical USB failure.

Both new test_tx_ownership.py scripts extract the actual CDC_Transmit_HS wrapper with a delayed-read driver stub. They reproduce overwrite when the caller rebuilds its buffer before BUSY. The tx_ownership_review.h candidate snapshots into one dedicated 65-byte slot (sized only for the reviewed reports), refuses busy reuse and quarantines ambiguous completion until external proof of endpoint quiescence. Completion tokens are synthetic test inputs; the ST callback does not supply these tokens. Ordinary reset must not reclaim an active buffer without quiescence. No retry, real endpoint abort, callback token mapping, concurrent ISR serialization or deployed TX fix is claimed.

## Pure decode and publication boundary

The common command_candidate_review.h is a side-effect-free complete-frame decoder for 0x21 and 0x61/62/63/64. It validates frame length and both checksums, preserves signed int32 raw angles, rejects vehicle effort outside -100..100, and classifies target vs request. Output remains unchanged on rejection. It does not set motor targets, execute requests, select physical limits, authorize motion, or establish stream reassembly/provenance. Target flag/control/process and beep fields retain wire semantics; further semantic checks must be selected separately. Current 0x62 treats any nonzero value as enable, 0x63 ignores payload value. These facts are not authorization to enable.

Actual vehicle parser writes directly to receive_pc_cmd_arm_msg_data and republishes cached commands. DMmotor_task.c detects a transition to process_state==6 by comparing pc_ctrl_process_last_state; this is already an edge test in the PC-controlled branch, not proof of exactly-once across all modes/resets. Preserve the entire held 0x21 packet as owner requested, without inventing a new event on recovery. Actual leader parser directly writes target globals and timestamp, enable/hold/beep request flags; service consumes flags later. A future decoder must distinguish persistent target from one-shot requests and use an atomic publication fence. Do not execute I/O under a critical section. Duplicate identical wire data cannot distinguish a deliberately repeated request from a replay; do not silently choose semantics.

## Other vehicle IDs remain integration blockers

In USER/Task/Transmission/transmission_task.c, USB_CMD_CHASSIS_DATA_LEN is 12, but uppack_pc_cmd_chassis_data reads the third scalar from Rx_data[24..27] (outside that nominal 12-byte payload). Actual dispatcher does not enforce exact length for 0x12, 0x14 or 0x38. Chassis and voice signed high-byte shifts also remain in source; earlier arm-only fix does not cover them. The intended navigation format and sender must be checked before changing offsets or lengths. The new decoder explicitly rejects those IDs rather than guessing a layout. No existing behavior is changed.

## Verification scope

Host-only tests use strict C11 warnings and UBSan. TX test exercises 1000 busy/completion cycles per firmware and quarantine, invalid lengths, stale completion and token exhaustion. Candidate test exercises five IDs, signed integer extremes, 121 corrupt/truncated/out-of-range effort cases per firmware, unknown ID and legacy length. These are model tests, not hardware traces or a replacement of the production parsers. Candidate decode is not yet composed with the actual RX lease commit; multiple frames per event and frames spanning events require a reviewed arrival-age/commit contract. See the actual CI logs before asserting success.


## Actual CI evidence

- Vehicle 02c115f5d87a0d773b5f610f8bda401dbaf3918c: [host CI](https://github.com/o0yangsun/Engineering_Robot_H723_/actions/runs/50239451344), job 154948261072, passed.
- Leader 05ff06e623f7523fb7cdd74c5f8929e9168c3fb8: [host CI](https://github.com/o0yangsun/UserController/actions/runs/50239469818), job 154948319318, passed.

Both logged delayed-read overwrite reproduced; 1000 busy/completion cycles plus quarantine/token bounds PASS; five message IDs, signed bounds and 121 corrupt/truncated/effort cases PASS. These are identical common tests on both repositories, not 2000 distinct scenarios.

Python joint CI pins were updated at 5bd7aa06b71399300802b211d33edaca6b5712e8. In addition to prior actual parser tests, the new workflow runs both firmware ownership and pure decoder suites, and compares pure candidate fields for 256 Python-generated target frames to exact encoded integers and original C receiver outputs. [Joint CI](https://github.com/o0yangsun/lerobot_h723/actions/runs/50239722834) was queued at initial inspection; check terminal result. The old pinned joint results remain historical evidence.
