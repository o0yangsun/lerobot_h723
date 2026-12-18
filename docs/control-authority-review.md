# Control authority and recovery candidate (offline only)

The owner-confirmed vehicle behavior remains **hold the entire last accepted command on link loss**, including signed gripper effort and control/process fields. This does not imply a physical stop. The leader's existing explicit hold/disable and default no-automatic-release policy are distinct. Nothing in this candidate sends a packet, controls a motor, changes firmware, or restores the temporarily blocked homing/lock_here paths.

## Model

[review/authority_model.py](../review/authority_model.py) is an isolated executable contract. [examples/selftest_authority_model.py](../examples/selftest_authority_model.py) exercises it. Test tick values are dimensionless fixtures, not deployment timings.

| State | Motion acceptance | Transition |
|---|---|---|
| DISCONNECTED | None | New generation opens read-only or recovery-pending |
| READ_ONLY | None | Fresh required feedback plus explicit approval and externally verified transition |
| ACTIVE | Only current generation/mode, validated fresh action, monotonic sequence | Required feedback timeout/invalidity, action idle timeout or explicit fault revoke authority |
| FAULT_LATCHED | None | Explicit recovery start with strictly newer generation |
| RECOVERY_PENDING | None | Fresh generation feedback, new approval and externally verified transition |

Modes: teleop requires leader and follower feedback; policy requires follower feedback; reverse requires leader feedback. A mode is mutually exclusive within a grant; this is not a deployed arbitration mechanism. The model does not equate leader lock state with operator permission. Repeated or older feedback sequence, previous generation, cached event and pre-generation arrival are rejected. Poll checks deadline BEFORE accepting new data, so late arrivals cannot hide an already observable gap. Actions issued before the grant, from the future, expired, duplicate/older sequence, regressing issue time, wrong mode/generation or failed validation cannot replace the retained command. A fault or disconnect after grant but before any accepted action still requires recovery.

The model retains immutable bytes of the last locally accepted vehicle command; reverse targets do not overwrite that cache. It does not claim transmission, firmware acceptance, acknowledgement, or physical motion. The existing C vehicle host adapter uses uint32 serial-number epochs (with wrap); this Python candidate uses unbounded increasing integer generations. A mapping across actual host/firmware resets has not been designed. Neither the existing 0x21 nor 0x60/0x61 wire format carries trusted generation/sequence/source/time information.

## Evidence boundary and deployment decisions

- approved and transition_verified are externally supplied test booleans, NOT authentication or an implemented motion-transition check. Mode labels are NOT authenticated producer identities. fresh_event and received_at are assumed trustworthy. No attempt is made to prove underlying encoder sample freshness.
- Choose physical rearm authority and verified initial-target/pose/gripper compatibility, allowable transition deviation, velocity/ramp, and any action-idle timeout before integration. Do not use the arbitrary test ticks as robot parameters.
- Decide how generation is created, persisted or negotiated after host/MCU reboot, how a delayed write is fenced, and whether to extend wire protocol. Existing identical valid fresh wire bytes cannot prove replay vs deliberate repeat. No existing frame layout has been changed.
- A future transport must ensure atomic validation/dispatch, real USB arrival provenance, buffer ownership, and acknowledged HOLD execution if required before enable. The 0x60 lock bit alone is not a HOLD acknowledgement. The Python model is serialized and does not solve ISR/RTOS concurrency.
- Neither normal command holding nor the absence of new command writes is an emergency stop. Actual hardware acceptance, independent stop/support and runtime memory measurements remain outstanding.

## Reproduce

```sh
python examples/selftest_authority_model.py
```

The script runs directed tests plus 250 seeded 100-event adversarial traces (25,000 total events), checking generation monotonicity, accepted-action counts, state invariants and immutability of the retained command. It also uses the real Python encoder for a complete 33-byte vehicle frame, testing signed gripper and control/process fields across simulated fault/recovery. These are finite traces, not exhaustive formal verification. The model is not imported by live device classes or included as a production gate.
