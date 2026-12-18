# LeRobot H723

[![Hardware-free checks](https://github.com/o0yangsun/lerobot_h723/actions/workflows/ci.yml/badge.svg?branch=review%2Flatest-protocol)](https://github.com/o0yangsun/lerobot_h723/actions/workflows/ci.yml)

**A LeRobot-compatible Python integration for a custom STM32H723 leader controller and a vehicle-side follower arm.**

[简体中文工程手册](README.zh-CN.md) · [Deployment & reproducibility](docs/deployment.md) · [Safety review](docs/safety.md) · [CI evidence](docs/three-repo-regression.md) · [Contributing](CONTRIBUTING.md) · [Apache-2.0](LICENSE)

> **Status: review candidate, not a hardware-certified release.** The review branches have host regression and firmware build evidence. Host CI does not validate physical USB behavior, FreeRTOS timing, servo/CAN bus behavior, mechanical safety or emergency-stop performance. Do not infer permission to run motion or flash firmware from a green CI badge.

## What this project does

This repository provides the PC-side middleware between [LeRobot](https://github.com/huggingface/lerobot) and two custom STM32H723 boards:

- **Leader:** a six-axis operator arm using Feetech STS3215 servos, with a sensor-only seventh gripper feedback channel in the current PC protocol.
- **Follower:** a vehicle-side six-axis Damiao arm with a gripper controlled by a signed, normalized effort value.
- **PC middleware:** reads both USB CDC links, translates protocol frames, maps leader joint coordinates to follower targets, applies configured bounds, and exposes LeRobot device classes.

The mobile base is not currently exposed as a LeRobot action by this package.

## System architecture

```text
Leader H723 ── USB CDC (0x60–0x64) ──┐
                                    ├── Python middleware / LeRobot
Vehicle H723 ─ USB CDC (0x20/0x21) ─┘
```

| Link | Current PC protocol | Purpose |
|---|---|---|
| Leader → PC | `0x60` | Feedback |
| PC → Leader | `0x61` | Target; `0x62` enable request; `0x63` explicit HOLD; `0x64` buzzer |
| Vehicle → PC | `0x20` | Joint and gripper feedback |
| PC → Vehicle | `0x21` | Six-axis target and signed normalized gripper effort |

The Python package is deliberately separate from both firmware projects. Firmware details, exact reviewed revisions and build instructions are linked below.

## Repository map

| Repository | Responsibility | Review branch |
|---|---|---|
| [lerobot_h723](https://github.com/o0yangsun/lerobot_h723) | Python middleware, LeRobot device classes, protocol codecs and host tests | `review/latest-protocol` |
| [UserController](https://github.com/o0yangsun/UserController/tree/review/wire-regression) | Leader STM32H723 firmware and USB CDC receive path | `review/wire-regression` |
| [Engineering_Robot_H723_](https://github.com/o0yangsun/Engineering_Robot_H723_/tree/review/pc-command-watchdog) | Vehicle/follower STM32H723 firmware and USB CDC receive path | `review/pc-command-watchdog` |

## Features

- LeRobot plugin registration for `ArmH723Leader` and `ArmH723Follower`.
- Shared frame encoding/decoding and USB serial transport.
- Explicit joint naming, sign handling, affine mapping and configured target bounds.
- Freshness checks and conservative host-side motion gates for invalid, stale or missing feedback.
- Reconnect handling that clears receive buffers and incomplete frames before accepting a new USB CDC session.
- Hardware-free protocol, lifecycle, safety, CLI and packaging regression tests.

## Reproduce the Python checks without hardware

Use Python 3.12 in a clean virtual environment. These checks do not require either H723 board.

```bash
git clone -b review/latest-protocol https://github.com/o0yangsun/lerobot_h723.git
cd lerobot_h723
python -m venv .venv
# Linux/macOS:
source .venv/bin/activate
# Windows PowerShell:
# .venv\Scripts\Activate.ps1
python -m pip install --upgrade pip
python -m pip install -e . draccus build twine

python examples/selftest_current_wire.py
python examples/selftest_shared_wire.py
python examples/selftest_legacy_tool_guards.py
python examples/selftest_upstream_loss.py
python examples/selftest_follower_loss.py
python examples/selftest_action_validation.py
python examples/selftest_reverse_feedback.py
python examples/selftest_direct_leader_guards.py
python examples/selftest_authority_model.py
python examples/selftest_serial_transport.py
python examples/selftest_lifecycle.py
python examples/selftest_protocol.py
python examples/selftest_middleware.py
python examples/selftest_safety_guards.py
python examples/selftest_pair_safety.py
python examples/selftest_cli_draccus.py

python -m build
python -m twine check dist/*
```

The three-repository integration harness also exercises the firmware receive paths and downstream control branches using host stubs. In a workspace with all three repositories checked out at the pinned review commits, run it from this repository:

```bash
git clone -b review/pc-command-watchdog https://github.com/o0yangsun/Engineering_Robot_H723_.git ../Engineering_Robot_H723_
git -C ../Engineering_Robot_H723_ checkout d7484926df6c74e4757c4031ce8a5aec50d1ce85
git clone -b review/wire-regression https://github.com/o0yangsun/UserController.git ../UserController
git -C ../UserController checkout 0ff4d64f66dc04091df65ef1c0ce684f574edcee
python examples/selftest_cdc_receive_characterization.py ../Engineering_Robot_H723_ ../UserController
```

This Linux host harness requires Git and a C11 host compiler (`cc`). The script checks the exact firmware commit SHAs embedded in the test file; the checkout commands above pin those revisions rather than relying on moving branch heads. The host harness verifies production-source logic, but its RTOS Topic, motor/servo I/O and hardware time sources are stubbed. It does not prove physical execution or timing.

### LeRobot compatibility

The project is installed into an existing LeRobot environment rather than declaring LeRobot as a package dependency:

```bash
python -m pip install lerobot==0.7.1
python -m pip install -e .
python examples/check_upstream_compatibility.py
python examples/check_upstream_cli.py
```

LeRobot 0.7.1 is an observed compatible test environment, not a guarantee for other versions. The CLI checks are offline and do not start a robot control loop.

## Build the firmware (build only)

See [deployment and reproducibility](docs/deployment.md) for the pinned toolchain and exact commands for both firmware repositories. The documented Debug/Release builds do not flash a board.

## Important behavior and safety boundaries

- **DTR is a receive-session boundary, not an emergency stop.** The reviewed firmware paths clear queued receive data and incomplete frames while preserving the last accepted target.
- **There is no wire-level session ID or sequence number.** DTR cannot distinguish a stale payload that the host deliberately retransmits after reopening from a genuinely new payload.
- **Vehicle behavior:** the current production PC-control path retains and continues applying the last valid target. There is no production communication-age timeout in that path; the arm may continue moving toward the retained target.
- **Leader behavior:** the existing 200 ms stale-target gate suppresses later PC goal writes after timeout. It does not command the current position. An explicit `0x63 HOLD` follows a separate current-position capture/write path.
- A reconnect does not authorize motion. An independent emergency stop, supervision, mechanical safeguards and a reviewed re-arm procedure are required for hardware acceptance.

Read [safety.md](docs/safety.md) and [release-checklist.md](docs/release-checklist.md) before any hardware work.

## Validation evidence

The current review evidence includes:

- All 32 non-empty split positions of the vehicle `0x21` frame and all 34 split positions of the leader `0x61` frame in the DTR receive-session regression.
- Vehicle production-source path from frame unpacking through Topic wrappers to the PC motor-control branch, with Topic and motor calls stubbed.
- Leader production-source path distinguishing the 200 ms stale-target gate from explicit `0x63 HOLD`, with HAL tick and STS3215 I/O stubbed.
- Hardware-free CI, package checks and pinned three-repository integration runs.

See [three-repository regression evidence](docs/three-repo-regression.md) for commit pins, workflow links and limitations. The evidence is not a substitute for physical USB/RTOS/actuator acceptance.

## Licensing

The Python package in this repository is licensed under [Apache-2.0](LICENSE). This license does **not** automatically apply to the linked firmware repositories or their vendor SDKs and third-party components. See the [firmware license inventory](docs/firmware-third-party-audit.md).

## Contributing

Focused changes and reproducible tests are welcome. See [CONTRIBUTING.md](CONTRIBUTING.md); preserve third-party notices and clearly label evidence as hardware, simulation or static/host analysis.
