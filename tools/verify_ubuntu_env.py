"""Ubuntu 侧环境自检 —— 装完环境后跑一遍，确认"软件层面"这条链路是通的。

    .venv/bin/python tools/verify_ubuntu_env.py

**不含任何硬件动作**：不打开串口、不发帧。硬件相关检查另有两个只读脚本：
    examples/probe_both_arms.py   读两臂姿态 + 差值（只读，不发帧）
    examples/probe_car_state.py   读车端固件变量（需 OctoLink）
"""

from __future__ import annotations

import importlib
import os
import shutil
import sys

FAIL: list[str] = []


def sec(t: str) -> None:
    print("\n── %s ──" % t)


def ok(cond: bool, msg: str) -> None:
    print("  %s %s" % ("✅" if cond else "❌", msg))
    if not cond:
        FAIL.append(msg)


sec("Python")
print("  解释器 :", sys.executable)
print("  版本   :", sys.version.split()[0], sys.version.split("(")[1][:20] if "(" in sys.version else "")
ok(sys.version_info >= (3, 12), "Python >= 3.12（lerobot 0.6.2 的硬要求）")

sec("核心包")
WANT = ["torch", "torchvision", "numpy", "serial", "lerobot", "lerobot_arm_h723"]
for mod in WANT:
    try:
        m = importlib.import_module(mod)
        ver = getattr(m, "__version__", "?")
        path = os.path.dirname(getattr(m, "__file__", "") or "")
        print("  ✅ %-18s %-14s %s" % (mod, ver, path))
    except Exception as e:  # noqa: BLE001
        print("  ❌ %-18s %s: %s" % (mod, type(e).__name__, e))
        FAIL.append("import %s" % mod)

sec("CUDA")
try:
    import torch

    print("  torch            :", torch.__version__)
    avail = torch.cuda.is_available()
    print("  cuda.is_available:", avail)
    if avail:
        print("  GPU              :", torch.cuda.get_device_name(0))
        print("  compute capability:", torch.cuda.get_device_capability(0))
        print("  torch.version.cuda:", torch.version.cuda)
    else:
        print("  ⚠️ CUDA 不可用 —— teleoperate/record 不受影响；训练会退回 CPU（慢很多）")
        print("     排查：nvidia-smi 是否有输出、驱动版本是否支持 cu128")
except Exception as e:  # noqa: BLE001
    print("  ❌", e)
    FAIL.append("torch cuda 检查")

sec("nvidia-smi")
if shutil.which("nvidia-smi"):
    os.system("nvidia-smi --query-gpu=name,driver_version,memory.total --format=csv,noheader 2>&1 | head -3")
else:
    print("  (未安装 nvidia-smi)")

sec("lerobot 命令行")
# ★ 别只用 shutil.which()：**SSH 非交互执行时 PATH 里没有 .venv/bin**
#   （因为没 source activate），which 会误报"未找到"，而脚本其实就躺在
#   .venv/bin/ 下。本脚本第一次跑就栽在这儿 —— 差点去查 uv 的 bug。
#   判据：看 sys.executable 同目录（venv 的 bin）里到底有没有。
venv_bin = os.path.dirname(sys.executable)
for exe in ["lerobot-teleoperate", "lerobot-record", "lerobot-train", "lerobot-calibrate"]:
    hit = shutil.which(exe)
    local = os.path.join(venv_bin, exe)
    if not hit and os.path.exists(local):
        print("  ✅ %-22s %s" % (exe, local))
        print("     └ 仅存在于 venv 内，PATH 里没有 ⇒ 跑之前要 `source .venv/bin/activate`，"
              "或用全路径调用")
        hit = local
    else:
        print("  %s %-22s %s" % ("✅" if hit else "❌", exe, hit or "未找到"))
    if not hit:
        FAIL.append("CLI %s" % exe)

sec("CLI 实际可运行性（真的执行一次 --help）")
try:
    import subprocess

    exe = os.path.join(venv_bin, "lerobot-teleoperate")
    r = subprocess.run([exe, "--help"], capture_output=True, text=True, timeout=120)
    head = [ln for ln in (r.stdout or r.stderr).splitlines() if ln.strip()][:4]
    if r.returncode == 0 and head:
        print("  ✅ lerobot-teleoperate --help 正常（退出码 0）")
        for ln in head:
            print("     ", ln[:96])
    else:
        print("  ❌ 退出码 %s" % r.returncode)
        for ln in (r.stderr or "").splitlines()[:8]:
            print("     ", ln[:120])
        FAIL.append("lerobot-teleoperate --help")
except Exception as e:  # noqa: BLE001
    print("  ❌", type(e).__name__, e)
    FAIL.append("CLI 运行测试")

sec("我们注册的设备类")
try:
    import lerobot_arm_h723  # noqa: F401  触发 @register_subclass

    from lerobot_arm_h723 import ArmH723Follower, ArmH723Leader

    print("  ArmH723Leader.name   =", ArmH723Leader.name)
    print("  ArmH723Follower.name =", ArmH723Follower.name)
    ok(ArmH723Leader.name == "arm_h723_leader", "leader 注册名")
    ok(ArmH723Follower.name == "arm_h723_follower", "follower 注册名")
except Exception as e:  # noqa: BLE001
    print("  ❌", type(e).__name__, e)
    FAIL.append("导入我们的设备类")

sec("lerobot 能否按名字找到我们的类")
try:
    from lerobot.robots.config import RobotConfig
    from lerobot.teleoperators.config import TeleoperatorConfig

    import lerobot_arm_h723  # noqa: F401

    for cls, key, label in ((RobotConfig, "arm_h723_follower", "Robot"),
                            (TeleoperatorConfig, "arm_h723_leader", "Teleoperator")):
        found = False
        for attr in ("get_choice_class", "_get_choice_class", "get_subclass"):
            if hasattr(cls, attr):
                try:
                    getattr(cls, attr)(key)
                    found = True
                    break
                except Exception:  # noqa: BLE001
                    pass
        # 兜底：直接看注册表
        reg = getattr(cls, "_registry", None) or getattr(cls, "registry", None)
        if isinstance(reg, dict) and key in reg:
            found = True
        print("  %s %-9s '%s' %s" % ("✅" if found else "⚠️", label, key,
                                     "已注册" if found else "（用 API 探测不到，但不代表没注册 —— 以实际 CLI 运行为准）"))
except Exception as e:  # noqa: BLE001
    print("  ⚠️ 探测注册表失败（不影响后续，真正的判据是 CLI 能否启动）：", e)

sec("串口符号链接（udev）")
for path in ["/dev/ttyACM-leader", "/dev/ttyACM-follower"]:
    exists = os.path.exists(path)
    real = os.path.realpath(path) if exists else "-"
    print("  %s %-26s → %s" % ("✅" if exists else "❌", path, real))
    if not exists:
        FAIL.append("udev %s" % path)
print("  （组/权限）", end=" ")
os.system("ls -l /dev/ttyACM* 2>/dev/null")

print()
print("=" * 60)
if FAIL:
    print("❌ 有 %d 项未通过：" % len(FAIL))
    for f in FAIL:
        print("   -", f)
    sys.exit(1)
print("✅ 环境自检全部通过")
