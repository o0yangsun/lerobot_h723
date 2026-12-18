# Deployment and reproducibility / 部署与复现

**Review candidate, not a hardware-certified release. / 当前为审查候选版本，不是真机验收版本。**

## 1. Reproduce without hardware / 无硬件复现

Use Python 3.12 and an isolated environment. Clone the review branch, not an unverified combination of default branches. No USB devices are needed for these commands.

使用 Python 3.12 独立环境，先检出审查分支。以下命令不需要连接机器人。

```sh
git clone -b review/latest-protocol https://github.com/o0yangsun/lerobot_h723.git
cd lerobot_h723
python -m venv .venv
# Linux/macOS: source .venv/bin/activate
# Windows PowerShell: .venv\Scripts\Activate.ps1
python -m pip install -e . draccus build twine
python examples/selftest_current_wire.py
python examples/selftest_shared_wire.py
python examples/selftest_legacy_tool_guards.py
python examples/selftest_protocol.py
python examples/selftest_middleware.py
python examples/selftest_safety_guards.py
python examples/selftest_pair_safety.py
python examples/selftest_cli_draccus.py
python -m build
python -m twine check dist/*
```

For the separately tested upstream environment, install LeRobot 0.7.1 into a fresh Python 3.12 virtual environment; this is an observed compatible version, not a guarantee for other versions. Install this package there and run the two probes.

真实 LeRobot 兼容性曾在 0.7.1 验证通过，其他版本不能自动视为兼容。建议另建环境：

```sh
python -m pip install lerobot==0.7.1
python -m pip install -e .
python examples/check_upstream_compatibility.py
python examples/check_upstream_cli.py
```

The CLI probe checks discovery/help and offline pair configuration only. It does not launch a control loop. / CLI 自检仅检查插件发现、帮助及离线配对，不启动控制循环。

## 2. Build firmware only / 仅编译固件

Use Ubuntu 24.04, ARM GCC 13.2.1 (CI observed version), CMake 4.0.3 and Ninja 1.11.1.4. The two projects use their checked-in CMake and linker scripts. Use separate output directories for each build.

两套工程沿用各自的 CMake 和链接脚本，Debug/Release 分别构建；不连接调试器，不烧录。

```sh
sudo apt-get update
sudo apt-get install -y --no-install-recommends gcc-arm-none-eabi libnewlib-arm-none-eabi libstdc++-arm-none-eabi-newlib
python -m pip install cmake==4.0.3 ninja==1.11.1.4
git clone -b review/pc-command-watchdog https://github.com/o0yangsun/Engineering_Robot_H723_.git
git clone -b review/wire-regression https://github.com/o0yangsun/UserController.git
for project in Engineering_Robot_H723_ UserController; do
  for mode in Debug Release; do
    cmake -S "$project" -B "$project/build-$mode" -G Ninja -DCMAKE_BUILD_TYPE="$mode"
    cmake --build "$project/build-$mode" --parallel 2
  done
done
```

Exact reviewed revisions, evidence and known limitations: [three-repository regression](three-repo-regression.md). The Git branch heads may move; use the recorded commit SHA to reproduce a particular result. These commands produce local firmware files but do not establish redistribution permission or hardware safety. Release uses existing -Ofast; behavior must be tested on hardware.

## 3. Offline configuration gate / 离线配置预检

Run examples/preflight_pair.py with the same configuration arguments intended for the official teleoperate CLI. Use the reviewed example in check_upstream_cli.py as a non-hardware reference. Check matching joint keys, both gripper modes, explicit binary threshold if selected, calibrated mapping file, correct coordinate frame and chosen physical bounds. The upstream CLI does not automatically run this preflight.

该脚本不打开串口，也不发控制帧。实际夹爪模式、阈值、标定和限位须由操作者确认，不把 CI 测试值当作实机配置。主臂七路与默认六路从臂配置可能不匹配。

## 4. Supervised hardware acceptance / 真机验收门槛

Do not run legacy HIL or live examples solely because software CI is green. Existing historical README and tools may describe outdated gripper fields, old protocol revisions or previous physical tests. Validate each script against the current protocol before use. The current 0x21 gripper byte is signed normalized effort, not binary 0/1.

在完成独立急停、机械支撑、空载隔离、控制权限和测试方案审核之前，不执行运动脚本、调试器写入或烧录。断流保持最后有效命令（可能继续运动至目标），并非急停。恢复授权及目标衔接仍待确认。只读串口检查也须在正确硬件和安全隔离下进行。记录固件 SHA、环境、姿态和证据级别；真机数据不可由模拟结果替代。

See [safety](safety.md), [release checklist](release-checklist.md) and [firmware license audit](firmware-third-party-audit.md).

On this review branch the four legacy follower HIL/debugger entry points are temporarily blocked, and teleop_direct.py --live is blocked; only its serial read-only preview remains available with leader alignment disabled. See release-checklist.md. / 四个旧真机工具和直接遥操作 live 入口暂时锁定，待审核恢复。
