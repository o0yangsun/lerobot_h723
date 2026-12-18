# STM32 USB RX ownership review / 接收所有权审查

Review-only design. Neither firmware production task, USB callback, IRQ priority, motor parameter nor wire protocol is changed.

## Actual source baseline

Both firmware revisions use the same CDC callback blob 10a267ff9039972980c15ded8b1bf013bffccca8. It copies each OUT event into one global USB_Received_Data, assigns USB_Received_Len and sets USB_Data_Ready_Flag, then rearms reception. Existing host regression reproduces overwrite. Volatile on the flag is not ownership or synchronization.

- [Vehicle callback](https://github.com/o0yangsun/Engineering_Robot_H723_/blob/5534bc32bf1140a973dfd74cb620c6596e2d196b/USB_DEVICE/App/usbd_cdc_if.c#L265-L281), [consumer](https://github.com/o0yangsun/Engineering_Robot_H723_/blob/5534bc32bf1140a973dfd74cb620c6596e2d196b/USER/Task/Transmission/transmission_task.c#L140-L158): consumer clears length and flag after parsing; ISR can overwrite data or introduce an event before clear.
- [Leader callback](https://github.com/o0yangsun/UserController/blob/235bc7abad1b93dd4d0e9972b5727ac2b3ad24b1/USB_DEVICE/App/usbd_cdc_if.c#L265-L281), [consumer](https://github.com/o0yangsun/UserController/blob/235bc7abad1b93dd4d0e9972b5727ac2b3ad24b1/User/Module/Usb_Pc/usb_pc_link.c#L338-L365): clears flag and length before parsing but retains a pointer to shared data.
- Both CDC Init/DeInit paths lack application-level queue invalidation. USB Reset/Suspend/Resume/Disconnect callbacks call the ST stack; the application still needs a reviewed epoch lifecycle. Host port open/close is not necessarily USB detach or class deinit.
- Both Core/Inc/FreeRTOSConfig.h files specify 1 kHz tick, preemption and static allocation; configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY is 5. USB_DEVICE/Target/usbd_conf.c sets OTG_HS_IRQn to priority 5, FULL speed, DMA disabled. These static values do not prove every runtime context is safe for FromISR APIs. Confirm priority grouping, initialization before scheduler, callback context and actual interrupt masking on target.

## Isolated ownership candidate

Both review branches now contain identical rx_ownership_review.h and test_rx_ownership.c (vehicle review/watchdog and leader review/wire). All calls require external serialization. Host tests supply pthread mutex/condition variables, **not** an STM32 critical section implementation.

1. Producer takes a bounded copy of the OUT event, retaining epoch, original receipt tick and sequence, before publishing the slot. The source buffer can be reused independently.
2. Consumer takes a task-owned snapshot and a single outstanding lease. It may parse outside the serialization domain; taking a slot does not authorize later publication.
3. Commit rechecks armed state, generation, lease and original arrival age. Valid commit is only a small model-local candidate copy. Do not call motor or USB I/O under the critical section. Overflow, disconnect, new generation or expiry fences the detached lease and retains last committed bytes. A malformed candidate does not renew acceptance.
4. Re-arm requires a newer uint32 generation under half-range ordering. Sequence exhaustion faults rather than reusing a token within a generation. Time comparisons require a bounded interval shorter than half the tick range. Generation/ticks are trusted model inputs; no real transport provenance or recovery authorization is implemented.

Two 2048-byte slots and a 2048-byte consumer copy are experimental sizing, not selected deployment parameters. The small 33-byte candidate is an opaque test record, not a generic parser or actual vehicle/leader command publication mechanism. All actual frame lengths, routing, stream reassembly, event vs persistent control fields and authority rules must be designed at integration. A complete frame spanning several OUT events must retain conservative arrival provenance across fragments. No claim that current watchguard time is actual USB arrival time.

## Integration gates

- Decide ownership and context of init/reset/suspend/resume/disconnect, producer and task, including how the epoch is minted and synchronized with host recovery. USB stack reconfiguration is not operator consent.
- Evaluate bounded task/ISR critical sections or a static RTOS queue with appropriate FromISR APIs; mutex in host test is not suitable for interrupt context. Measure worst-case interrupt mask/copy time and runtime stack/heap high-water; do not place large snapshots on a small task stack without checking.
- Refactor actual parsers to side-effect-free candidate decode plus atomic publication or equivalent fencing, not simply a generation check followed by unprotected side effects. Do not use original parser functions inside the proposed commit lock. Separate one-shot requests from persistent targets; preserve owner-confirmed vehicle hold policy without inventing new action semantics.
- Queue size/overflow policy, real receipt clock, partial-frame lifetime, all vehicle IDs, actual command authority and task scheduling still require review. Also audit USB TX buffer lifetime and busy behavior before deployment.
- Run complete Debug/Release builds, then supervised USB timing and hardware acceptance. No motor control, flash, merge or production integration is part of this review.

## Test evidence

Candidate host tests force 500 two-thread interleavings per firmware (100 each: ordinary producer refill, overflow, epoch change, age expiry, disconnect). Boundary tests include wraparound, duplicate/old epoch, invalid candidate, oversize buffer, tick expiry, source reuse and sequence exhaustion. These are bounded forced schedules, not exhaustive race proof or RTOS execution. Results are tracked in the respective review CI.


Actual results (2026-12-18):
- Vehicle c3c13673a2fd6753c427a9691ddd19777e61d703: [host CI](https://github.com/o0yangsun/Engineering_Robot_H723_/actions/runs/50238687101), job 154945758942, passed.
- Leader f0e8d688c668c95da2186c58cbba7e008592fb02: [host CI](https://github.com/o0yangsun/UserController/actions/runs/50238692537), job 154945775038, passed.

Both report 500 forced pthread interleavings, 100 valid commits and 400 rejected stale leases, plus boundary assertions passed with strict warnings and UBSan. Host ABI sizes: queue 4184, snapshot 2072, candidate 44 bytes (6300 bytes combined, excluding other memory). These sizes are not measured STM32 RAM use, and the model is not linked into firmware production builds. Earlier pinned three-repo integration and Python full CI at 22d2f573eed69d34aab42d52fe9979a8cff6f23d are both confirmed passed ([joint](https://github.com/o0yangsun/lerobot_h723/actions/runs/50237779827), [Python](https://github.com/o0yangsun/lerobot_h723/actions/runs/50237779830)); their firmware pins remain the earlier baseline and are not claimed to cover the new ownership model.
