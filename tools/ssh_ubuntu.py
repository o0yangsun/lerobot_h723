"""SSH/SFTP 到 Ubuntu 主机的非交互工具（密码认证）—— 用于代码移植与远端调试。

⚠️ 安全：下面 USER/PASS 有默认值（便于本地一把过），**不要**把本文件提交到公开仓库。
   正式用法是 `export UBUNTU_PASS=...` 覆盖。

━━━ ★ 在 Git Bash 下必须设 MSYS2_ARG_CONV_EXCL（第一次跑就踩到的坑）━━━

Git Bash 会把「看起来像 Unix 路径」的**命令行参数**转换成 Windows 路径再交给原生程序。
于是 `put <本地> /home/nhs/x` 里的 `/home/nhs/x` 会被改写成
`C:/Program Files/Git/home/nhs/x` 之类，远端于是报

    FileNotFoundError: [Errno 2] No such file

—— 看起来像"远端目录不存在"，**其实目录好好的**（`sftp.stat()` 明明能拿到 mode）。
排查时很容易往"SFTP 权限/服务"方向跑偏。**判据**：先手写一段
`sftp.file(path,'wb')` 看能否写成功；能成功就说明是参数被转换了，不是远端问题。

⇒ 调用前一律加：
        export MSYS2_ARG_CONV_EXCL='*'

━━━ 用法 ━━━

    export MSYS2_ARG_CONV_EXCL='*'
    python tools/ssh_ubuntu.py probe                 # 探测远端环境
    python tools/ssh_ubuntu.py run "<shell 命令>"     # 执行命令
    python tools/ssh_ubuntu.py put <本地> <远端>      # 上传文件（远端用 / 开头的绝对路径）
    python tools/ssh_ubuntu.py get <远端> <本地>      # 下载文件

━━━ 已部署位置（2026-09-30）━━━

    /home/nhs/Desktop/h723_lerobot/lerobot_h723     中间层（本项目）
    /home/nhs/Desktop/h723_lerobot/lerobot          lerobot 官方仓库（含 .git，399 MB）

远端环境：Ubuntu 22.04 / Python 3.10.12 / 8 核 15 GB / 用户 nhs 在 dialout 组。
传输实测：282 MB 用 47.8 s（≈ 5.9 MB/s，走隧道 RTT ~192 ms）。
"""
from __future__ import annotations

import os
import sys
import time
from pathlib import Path

import paramiko

HOST = os.environ.get("UBUNTU_HOST", "192.168.3.169")
PORT = int(os.environ.get("UBUNTU_PORT", "22"))
USER = os.environ.get("UBUNTU_USER", "nhs")
PASS = os.environ.get("UBUNTU_PASS", "nhs")


def connect(timeout: float = 25.0) -> paramiko.SSHClient:
    c = paramiko.SSHClient()
    c.set_missing_host_key_policy(paramiko.AutoAddPolicy())
    c.connect(
        HOST, port=PORT, username=USER, password=PASS,
        timeout=timeout, banner_timeout=30, auth_timeout=30,
        look_for_keys=False, allow_agent=False,
    )
    return c


def run(c: paramiko.SSHClient, cmd: str, timeout: float = 300.0):
    _, out, err = c.exec_command(cmd, timeout=timeout, get_pty=False)
    o = out.read().decode("utf-8", "replace")
    e = err.read().decode("utf-8", "replace")
    rc = out.channel.recv_exit_status()
    return rc, o, e


def sftp_put(sftp: paramiko.SFTPClient, local: Path, remote: str, label: str = "") -> float:
    t0 = time.perf_counter()
    sftp.put(str(local), remote)
    dt = time.perf_counter() - t0
    size = local.stat().st_size
    print("  ↑ %-28s %8.2f MB  %6.1f s  %6.2f MB/s" %
          (label or local.name, size / 1e6, dt, (size / dt / 1e6) if dt > 0 else 0.0))
    return dt


PROBE_CMDS = [
    ("系统", "uname -a"),
    ("用户", "whoami; id"),
    ("家目录", "echo $HOME"),
    ("桌面目录", "ls -d $HOME/Desktop 2>/dev/null || ls -d $HOME/桌面 2>/dev/null || echo '(未找到 Desktop)'"),
    ("Python", "python3 --version 2>&1; which python3"),
    ("pip", "python3 -m pip --version 2>&1 | head -1"),
    ("CPU", "nproc"),
    ("内存", "free -h | head -2 | tail -1"),
    ("磁盘", "df -h $HOME | tail -1"),
    ("sudo", "sudo -n true 2>&1 && echo 'sudo 免密可用' || echo 'sudo 需要密码'"),
    ("串口设备", "ls /dev/ttyACM* /dev/ttyUSB* 2>/dev/null || echo '(当前没有串口设备)'"),
    ("用户组", "groups"),
]


def main() -> int:
    action = sys.argv[1] if len(sys.argv) > 1 else "probe"
    print("连接 %s@%s:%d ..." % (USER, HOST, PORT))
    try:
        c = connect()
    except Exception as e:  # noqa: BLE001
        print("❌ 连接失败：%s: %s" % (type(e).__name__, e))
        return 2
    print("✅ 已连接\n")
    try:
        if action == "probe":
            for name, cmd in PROBE_CMDS:
                rc, o, e = run(c, cmd)
                body = o.rstrip()
                if e.strip():
                    body += ("  [stderr] " + e.strip())
                print("── %s ──" % name)
                print(body if body else "(空)")
        elif action == "run":
            rc, o, e = run(c, sys.argv[2], timeout=1800)
            if o:
                print(o.rstrip())
            if e.strip():
                print("[stderr] " + e.rstrip())
            print("[exit=%d]" % rc)
            return rc
        elif action in ("put", "get"):
            sftp = c.open_sftp()
            try:
                if action == "put":
                    sftp_put(sftp, Path(sys.argv[2]), sys.argv[3])
                else:
                    sftp.get(sys.argv[2], sys.argv[3])
                    print("  ↓ 已下载到 %s" % sys.argv[3])
            finally:
                sftp.close()
        else:
            print("未知动作：%s" % action)
            return 2
    finally:
        c.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
