# Safety validation / 安全验证

This middleware is not a safety-rated controller. A stopped host command stream is not an emergency stop: firmware may continue executing the last target.

## Existing behavior and review requirements

- Leader torque ownership: enable_torque marks a local flag after sending a request, without proving a transition from unlocked to locked. Test pre-existing hardware lock, failed acknowledgement and reconnect before changing ownership semantics.
- Stale feedback: hold_last_on_stale preserves the last measurement for collection continuity. It does not guarantee physical stopping. Test prolonged loss and recovery; select a deployment-specific timeout with firmware support.
- Follower relative limits: max_relative_target is optional. Validate fresh feedback, coordinate signs and configured limits before enabling it; do not infer a universal safe value.
- Affine mapping: an explicitly selected missing affine file now raises an error. Calibration completeness and numeric validation still require review.
- Joint names: reject ambiguous layouts in a future separately reviewed runtime change; test duplicates, extra channels and gripper ordering.

## Acceptance gates

1. Hardware-free simulated regression cases with no serial device access.
2. Review firmware watchdog and stop semantics.
3. Supervised hardware validation with independent emergency stop and appropriate mechanical safeguards.
4. Record firmware revision, configuration, observations and evidence level.

No runtime behavior is changed by this document. Do not deploy unvalidated safety changes.


## Confirmed vehicle communication-loss policy

The owner confirmed that the vehicle must keep the last accepted command during a link outage. The current vla transmission task caches the latest valid arm packet and the PC control branch consumes that cache. This is command holding, not necessarily holding measured position; the arm may continue moving toward the held target. The gripper retains the last signed effort command. No automatic torque release, zero target or physical stop is inferred from a communication timeout.

Graceful Python disconnect remains a separate operation: only a fresh, successfully decoded observation and a command sent in this session allow the existing current-position hold frame; its gripper field retains the last sent signed command, not the 0/1 observation echo. Otherwise the host closes without constructing a new command. This is not proof of delivery or safety.

## Recovery candidate and release gate

The host-only review adapter separates the immutable last accepted frame from the receive buffer and authorization state. Invalid frames, cached publications, timeout, disconnect and new-session authorization must not overwrite that frame or dispatch it as a new event. Reject duplicate or older session generations; clear incomplete frames before accepting a genuinely new session. The generation is currently an out-of-band test input, not a wire field or demonstrated USB session identity.

Before deployment, choose an explicit operator/authority rearm mechanism, obtain fresh feedback in the current session, validate the first target and gripper change against approved bounds, and establish a supervised transition back to normal tracking. No automatic resumption, thresholds, ramp rate or motor-control behavior is authorized by this review. The physical hold policy remains unchanged. Distinguish actual RX arrival time from task consumption time and verify that cached leader feedback cannot mask a lost upstream link by being sent as fresh commands.

Production integration additionally requires real USB/RTOS event provenance, atomic buffer ownership, validation of all vehicle message IDs, protection against repeating process-state events, firmware build and supervised hardware regression. The isolated review code is not deployed.
