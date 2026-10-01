# Ubuntu 部署记录（2026-09-30）

## 1. 远端信息

| 项 | 值 |
|---|---|
| 主机 | `192.168.3.169`（RTT ≈ 192 ms，走隧道而非本地局域网） |
| 用户 / 口令 | `nhs` / `nhs`（在 `dialout` 组 ⇒ 串口权限已具备） |
| 系统 | Ubuntu 22.04，内核 6.8.0-138 |
| Python | **3.10.12**（`/usr/bin/python3`，系统自带） |
| 硬件 | 8 核 / 15 GB 内存 / 345 GB 可用 |
| 已有串口 | `/dev/ttyACM0`（探测时已插着一个 CDC 设备） |

## 2. 部署位置与内容

```
/home/nhs/Desktop/h723_lerobot/
├── lerobot_h723/      ← 本项目（中间层）
│   ├── src/lerobot_arm_h723/   arm_h723_leader.py / arm_h723_follower.py / frame.py / joints.py
│   ├── examples/               32 个 py（含 goto_pose*.py / teleop_direct.py / probe_*.py）
│   ├── .calib/                 no-leader 标定目录（已带过去）
│   ├── tools/ssh_ubuntu.py     本次移植用的 SSH 工具
│   ├── pyproject.toml
│   ├── README.md / TOOLS_GUIDE.md
└── lerobot/           ← lerobot 官方仓库（**含 .git**，399 MB）
    └── 879 个 py；HEAD = 73ab8903 "fix(tests): restore TF32 after Flux training tests (#4740)"
```

## 3. 传输方式（rsync/sshpass 都没有，用 tar + SFTP）

```bash
export MSYS2_ARG_CONV_EXCL='*'     # ★ 不加这个，远端路径会被 Git Bash 改写（见下）
# 本地打包（注意：目标路径不要用 C:/ 开头，GNU tar 会把 "C:" 当远程主机名）
tar czf /tmp/lerobot.tar.gz --exclude='__pycache__' --exclude='*.pyc' \
        --exclude='.pytest_cache' --exclude='*.egg-info' -C <父目录> lerobot
# 上传 → 远端解包
python tools/ssh_ubuntu.py put <本地tar.gz> /home/nhs/Desktop/h723_lerobot/lerobot.tar.gz
python tools/ssh_ubuntu.py run "cd ~/Desktop/h723_lerobot && tar xzf lerobot.tar.gz && rm -f lerobot.tar.gz"
```
实测：399 MB 原始 ⇒ 打包 270 MB ⇒ 上传 **282.71 MB / 47.8 s ≈ 5.9 MB/s**。

### ★ 两个踩过的坑

1. **Git Bash 会改写命令行里的 Unix 路径**（给原生程序）：
   `put <本地> /home/nhs/x` 的远端参数被转成 `C:/Program Files/Git/home/nhs/x`
   ⇒ 远端报 `FileNotFoundError: [Errno 2]`，**看起来像远端目录不存在，其实好好的**
   （`sftp.stat()` 明明能拿到 mode）。**解**：`export MSYS2_ARG_CONV_EXCL='*'`。
2. **GNU tar 把 `C:` 当远程主机名**：
   `tar czf C:/.../x.tar.gz` 报 `Cannot connect to C: resolve failed`。
   **解**：目标用 `/tmp/...` 这类不带盘符的路径。

## 4. 换行符规范化（已处理）

Windows 复制过去的文本文件是 CRLF，Linux 侧 `git status` 于是报
**1063 files changed, 306471 insertions(+), 306471 deletions(-)** —— 吓人但没有实际内容：

**判据**：`git diff -w --shortstat`（忽略空白）输出为**空** ⇒ 纯换行符差异。

**处置**（已在远端执行，现在 `git status` 为 0 个改动）：
```bash
cd ~/Desktop/h723_lerobot/lerobot
git config core.autocrlf input
git checkout -- .          # 从索引按 LF 重新检出
```

## 5. ⚠️ 下一步要做的事（尚未做）

1. **建 venv**：远端 Python 3.10.12 是系统 python，Ubuntu 22.04 起是
   "externally-managed"，**不能直接 `pip install`**（会报 externally-managed-environment）。
   建议 `python3 -m venv ~/Desktop/h723_lerobot/.venv`（或装 `uv`，lerobot 官方更推荐 uv）。
2. **装 lerobot_h723 包**：`pip install -e ./lerobot_h723`
   —— 依赖里会拉 **torch**（较大，注意预留时间/带宽）。
3. **装 lerobot**：`pip install -e ./lerobot`（或按其文档用 uv 装 extra）。
4. **udev 规则按序列号固定串口**（否则设备名会随插拔顺序变）：
   主臂 SER `3148366C3233`、车端 SER `375039543233` ⇒ 固定成
   `/dev/ttyACM-leader` / `/dev/ttyACM-follower` 之类。
   ⚠️ 写 udev 规则要 `sudo`，而远端 **sudo 需要密码**。
5. **端到端验证**（对应 README 的步骤）：`probe_*` → `teleop_direct` → `lerobot-teleoperate`。

## 6. 常用命令备忘

```bash
export MSYS2_ARG_CONV_EXCL='*'
python tools/ssh_ubuntu.py probe                          # 环境探测
python tools/ssh_ubuntu.py run "ls ~/Desktop/h723_lerobot"  # 执行命令
python tools/ssh_ubuntu.py run "cd ~/Desktop/h723_lerobot/lerobot_h723 && python3 examples/probe_both_arms.py"
```
