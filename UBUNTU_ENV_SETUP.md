# H723 / lerobot 的 Ubuntu 环境搭建记录

**日期**：2026-09-30
**目标机**：`192.168.3.169`（用户 `nhs`，口令 `nhs`，sudo 口令同）
**最终结果**：✅ 环境自检 + 串口只读验证 **全部通过**（未做任何驱动机械臂的动作）

---

## 一、结论速览

| 项 | 值 | 说明 |
|---|---|---|
| Python | **3.12.14**（uv 下载的独立解释器） | ⚠️ 系统自带的 3.10.12 **不够用** |
| 虚拟环境 | `~/Desktop/h723_lerobot/.venv` | 由 uv 创建 |
| lerobot | `0.6.2`（editable，从本地源码） | `~/Desktop/h723_lerobot/lerobot` |
| 中间层 | `lerobot-arm-h723 0.1.0`（editable） | `~/Desktop/h723_lerobot/lerobot_h723` |
| torch | `2.11.0+cu128` | CUDA 可用，GPU = RTX 2060（算力 7.5） |
| pyserial | 3.5 | |
| 串口固定名 | `/dev/ttyACM-leader` → 主臂；`/dev/ttyACM-follower` → 车端 | udev 规则，按序列号绑定 |
| 连接工具 | `python tools/ssh_ubuntu.py probe / run / put / get` | 在 Windows 侧跑，密码非交互 |

**日常运行前只需一条**：
```bash
cd ~/Desktop/h723_lerobot && source .venv/bin/activate
```

---

## 二、安装步骤（可复现）

### 0) 前提确认
```bash
ls -l /dev/ttyACM*                 # 应能看到两块 STM32 CDC
udevadm info -q property -n /dev/ttyACM0 | grep ID_SERIAL_SHORT
#   主臂  3148366C3233
#   车端  375039543233
```

### 1) 装 uv（不需要 sudo）
```bash
curl -LsSf https://astral.sh/uv/install.sh -o /tmp/uv-install.sh
sh /tmp/uv-install.sh
~/.local/bin/uv --version          # 本次装到 0.12.21
```
> uv 装完会提示把 `$HOME/.local/bin` 加进 PATH。非交互 SSH 会话里直接用全路径 `~/.local/bin/uv` 最稳。

### 2) 用 Python 3.12 建 venv
```bash
cd ~/Desktop/h723_lerobot
uv venv --python 3.12 .venv        # ← 必须 ≥3.12，见坑 ①
.venv/bin/python -V                # Python 3.12.14
```

### 3) 装 lerobot（约 8 分钟，大头是 torch/CUDA）
```bash
cd ~/Desktop/h723_lerobot
UV_NO_PROGRESS=1 ~/.local/bin/uv pip install --python .venv/bin/python -e ./lerobot
```

### 4) 装中间层
```bash
cd ~/Desktop/h723_lerobot
UV_NO_PROGRESS=1 ~/.local/bin/uv pip install --python .venv/bin/python -e ./lerobot_h723
```

### 5) 固定串口名（udev，需要 sudo）
文件 `/etc/udev/rules.d/99-h723.rules`：
```
SUBSYSTEM=="tty", ATTRS{idVendor}=="0483", ATTRS{idProduct}=="5740", ATTRS{serial}=="3148366C3233", SYMLINK+="ttyACM-leader", GROUP="dialout", MODE="0666"
SUBSYSTEM=="tty", ATTRS{idVendor}=="0483", ATTRS{idProduct}=="5740", ATTRS{serial}=="375039543233", SYMLINK+="ttyACM-follower", GROUP="dialout", MODE="0666"
```
```bash
echo 'nhs' | sudo -S cp /tmp/99-h723.rules /etc/udev/rules.d/99-h723.rules
echo 'nhs' | sudo -S udevadm control --reload-rules
echo 'nhs' | sudo -S udevadm trigger --subsystem-match=tty
ls -l /dev/ttyACM*                 # 应出现两个符号链接
```
> **为什么必须做**：两块板都是 `0483:5740`，内核按枚举顺序给 `ttyACM0/1`。
> 换个插口或换个上电顺序，两个名字就会**对调** —— 而"把主臂当从臂发指令"是会让机械臂乱动的。

### 6) 自检
```bash
cd ~/Desktop/h723_lerobot
.venv/bin/python lerobot_h723/tools/verify_ubuntu_env.py     # 环境（纯软件）
.venv/bin/python lerobot_h723/examples/probe_both_arms.py \
    --leader /dev/ttyACM-leader --follower /dev/ttyACM-follower   # 串口（只读，不发帧）
```

---

## 三、★ 踩过的坑（这一节比上面重要）

### 坑 ①：系统 Python 太老 —— `lerobot 0.6.2` 要求 **Python ≥ 3.12**
- **现象**：`uv pip install -e ./lerobot` 报
  `Because the current Python version (3.10.12) does not satisfy Python>=3.12 and lerobot==0.6.2 depends on Python>=3.12 ... your requirements are unsatisfiable`
- **注意**：`lerobot_h723/pyproject.toml` 里写的是 `requires-python = ">=3.12"`，
  **和上游一致**，不是我们写错了。Ubuntu 22.04 自带的恰恰就是 3.10.12。
- **判据**：`python3 -V` 一下就知道了 —— 但**要在建 venv 之前看**，否则白建一个环境。
- **解**：`uv venv --python 3.12 .venv`（uv 会自动下载一个独立的 CPython 3.12，
  约 33 MB，**不动系统 python**）。装完 `uv python list` 能看到它在
  `~/.local/share/uv/python/` 下。

### 坑 ②：`ensurepip` 缺失 ⇒ `python3 -m venv` 直接不能用
- **现象**：`python3 -c "import ensurepip"` → `ModuleNotFoundError: No module named 'ensurepip'`
  ⇒ `python3 -m venv` 建出来的环境**没有 pip**。
- **常规解**：`sudo apt install python3-venv python3-pip`（要 sudo，动系统）
- **本次解**：**绕开** —— 用 uv，它自己下载解释器和包，完全不依赖系统 pip/ensurepip。
  这也是为什么选 uv 而不是 venv。

### 坑 ③：SSH 非交互执行时 `PATH` 里没有 `.venv/bin` ⇒ `which` 会骗你
- **现象**：自检脚本用 `shutil.which("lerobot-teleoperate")` 报**未找到**，
  于是我去查"uv 是不是没生成 entry point"…… 查了半天。
- **真相**：脚本**好好的**在 `.venv/bin/` 下（19 个 `lerobot-*` 都在）。
  因为**没 `source activate`**，非交互 shell 的 `PATH` 不含 `.venv/bin`。
  （而且我第一次 `ls .venv/bin` 的输出被 `tail` 截掉了，加剧了误判。）
- **判据**：看 `sys.executable` 的**同目录**里到底有没有那个文件，别只信 `which`。
- **解**：自检脚本已改成"先查 PATH，再查 venv 的 bin 目录"，并对后者打印提示。
  **日常跑命令要么先 `source .venv/bin/activate`，要么用全路径。**

### 坑 ④：★ 自定义设备**不会**自动出现在 `lerobot-*` 的 CLI 选项里
- **现象**：`lerobot-teleoperate --help` 的 `--robot.type` 里**没有** `arm_h723_follower`，
  `--teleop.type` 里也没有 `arm_h723_leader`（grep 结果为空）。
- **原因两条**：
  1. lerobot 在 **draccus 解析配置之前**才去 import 插件（`configs/parser.py` 的
     `load_plugin()`）⇒ 光看 `--help` 不带插件参数是看不到的；
  2. 更根本的：它按**发行包名**前缀自动发现第三方插件，而前缀是
     `lerobot_robot_*` / `lerobot_teleoperator_*`（**下划线**）。
     我们的发行名是 `lerobot-arm-h723`（连字符），**不匹配** ⇒ 不会自动发现。
- **解**：显式指定插件包，**跑任何 `lerobot-*` 命令都要带上**：
  ```bash
  --robot.discover_packages_path=lerobot_arm_h723
  # 或（两个写一个就够，import 一次会全部注册）
  --teleop.discover_packages_path=lerobot_arm_h723
  ```
- **验证方法**（等价于"插件链路全通"）：
  ```bash
  .venv/bin/lerobot-teleoperate --help --robot.discover_packages_path=lerobot_arm_h723 \
      | grep -o 'arm_h723_[a-z_]*' | sort -u
  # 应输出：arm_h723_follower / arm_h723_leader
  ```
- **补充**：想让"装上就自动发现"，把 `pyproject.toml` 的 `name` 改成
  `lerobot_robot_xxx` 之类（下划线）—— 但我们一个包同时提供 leader 和 follower，
  没法同时匹配两个前缀，**所以还是带 `discover_packages_path` 更省事**。

### 坑 ⑤（移植阶段）：Git Bash 会改写命令行里的 Unix 路径
- **现象**：`ssh_ubuntu.py put <本地> /home/nhs/x` 报
  `FileNotFoundError: [Errno 2] No such file`，看起来像"远端目录不存在"，
  但 `mkdir`、`stat` 明明都成功。
- **原因**：Git Bash 把**看起来像 Unix 路径的参数**转成 Windows 路径再交给原生程序
  （`/home/nhs/x` → `C:/Program Files/Git/home/nhs/x`）。
- **判据**：手写 `sftp.file(path,'wb')` 试写 —— **能成功**就说明是参数被转，不是远端问题。
- **解**：`export MSYS2_ARG_CONV_EXCL='*'`（写在 `tools/ssh_ubuntu.py` 的文件头了）

### 坑 ⑥（移植阶段）：GNU tar 把 `C:` 当远程主机名
- **现象**：`tar czf C:/Users/.../x.tar.gz` 报 `Cannot connect to C: resolve failed`
- **原因**：GNU tar 支持 `host:path` 语法（rsh 远程），`C:` 被当成了主机名
- **解**：tar 的目标路径别带盘符，用 `/tmp/...`
  （Git Bash 的 `/tmp` 实为 `C:\Users\12054\AppData\Local\Temp`，`cygpath -w /tmp` 可确认）

### 坑 ⑦（移植阶段）：Windows→Linux 的 CRLF 会让 `git status` 报上千个改动
- **现象**：远端 `git status` 报 **1063 files changed, 306471 insertions(+), 306471 deletions(-)**
- **判据**：`git diff -w --shortstat`（忽略空白）**输出为空** ⇒ 纯换行符差异，无实际内容改动
- **解**：
  ```bash
  git config core.autocrlf input && git checkout -- .
  ```
  ⚠️ 以后每次从 Windows 同步代码都会**重新引入**，要重复这一步

---

## 四、验证结果（2026-09-30）

### 环境自检 `verify_ubuntu_env.py`
```
✅ Python >= 3.12（实为 3.12.14）
✅ torch 2.11.0+cu128 / torchvision 0.26.0+cu128 / numpy 2.2.6 / pyserial 3.5
✅ lerobot 0.6.2        ← /home/nhs/Desktop/h723_lerobot/lerobot/src/lerobot
✅ lerobot_arm_h723 0.1.0
✅ CUDA 可用，GPU = NVIDIA GeForce RTX 2060，算力 (7, 5)，torch CUDA 12.8
✅ lerobot-teleoperate / -record / -train / -calibrate 四个命令都在
✅ lerobot-teleoperate --help 实际执行成功（退出码 0）
✅ ArmH723Leader.name = arm_h723_leader / ArmH723Follower.name = arm_h723_follower
✅ udev：/dev/ttyACM-leader → ttyACM0、/dev/ttyACM-follower → ttyACM1
✅ 环境自检全部通过
```

### 串口只读验证 `probe_both_arms.py`（**不发任何帧**）
```
主臂 /dev/ttyACM-leader    55.5 Hz  bad=0  locked=1（锁死）
车端 /dev/ttyACM-follower  52.6 Hz  bad=0
六路姿态差 全部 0.00°（两臂都在零位）
```
⇒ **上行链路、帧解析、串口权限、符号链接全部正常。**

### 还未做（等指令）
- ⬜ **驱动机械臂的实机验证**（用户要求"验证通过再上实机"，目前未动过任何关节）
- ⬜ 真实 lerobot 脚本层：`lerobot-teleoperate` 端到端
- ⬜ 相机（中间层已预留 `front` / `wrist` 两个槽位）
- ⬜ 从臂跟随速度 ≈ 14 °/s 的问题（详见 `README §七 #16`，**用户已决定暂不改**）

---

## 五、日常使用命令（复制即用）

### 在 Windows 侧（连 Ubuntu）
```bash
export MSYS2_ARG_CONV_EXCL='*'          # ★ 不加这个远端路径会被改写
cd /c/Users/12054/Desktop/lerobot_h723
python tools/ssh_ubuntu.py probe                                    # 环境探测
python tools/ssh_ubuntu.py run "ls ~/Desktop/h723_lerobot"          # 执行命令
python tools/ssh_ubuntu.py put <本地文件> <远端绝对路径>             # 上传
```

### 在 Ubuntu 侧
```bash
cd ~/Desktop/h723_lerobot
source .venv/bin/activate

# 只读检查（不动机械臂）
python lerobot_h723/examples/probe_both_arms.py \
    --leader /dev/ttyACM-leader --follower /dev/ttyACM-follower

# 真 lerobot 遥操作（★ 必须带 discover_packages_path）
lerobot-teleoperate \
    --robot.type=arm_h723_follower --robot.port=/dev/ttyACM-follower \
    --robot.id=arm_h723_follower \
    --robot.max_relative_target=0.2 \
    --robot.use_gripper=true --robot.gripper_control=torque \
    --teleop.type=arm_h723_leader --teleop.port=/dev/ttyACM-leader \
    --teleop.id=arm_h723_leader \
    --teleop.gripper_control=torque \
    --robot.discover_packages_path=lerobot_arm_h723 \
    --teleop.discover_packages_path=lerobot_arm_h723
```

> ★ **`--robot.max_relative_target=0.2` 不能漏**（漏了 = 完全不限速？不，漏了是默认 `None`
> 也就是"不限"，但真正的问题是**很多人写 0.05** ⇒ 从臂只剩 13.4 °/s，慢 2.3 倍）。
> 见 README §七 #16。
>
> ★ **夹爪默认是关的**（2026-10-13 补）：leader 的 `joint_names` 默认 7 路（含 `gripper`），
> 而 follower 的 `use_gripper` 默认 `False`（6 路）⇒ **两边键数不一致、夹爪进不了 action**。
> 要用夹爪必须补 `--robot.use_gripper=true`，且**两侧 `gripper_control` 取同一个值**
> （不匹配会静默错位：一边给 −1..+1、另一边按 0/1 读）。
> `torque` 模式用**已标定**的 center=0 / 死区 5° / 满量程 35° / sign=−1；
> `binary` 模式需要 `--teleop.gripper_threshold_rad`，**该阈值从未标定**（默认 None 只会告警并透传弧度）。
> ⚠️ 车端 `GF_POS_VALID` 必须为 1，否则夹爪命令一律被降级成零状态（源码默认 0）。

> ⚠️ 这里填的是 **Python 包名 `lerobot_arm_h723`**，
> 不是发行名 `lerobot-arm-h723`、也不是 `lerobot_h723.lerobot_arm_h723`。
> （包在 `src/lerobot_arm_h723/` 下，editable 安装后可直接 import。）
> 实测命令：`.venv/bin/lerobot-teleoperate --help --robot.discover_packages_path=lerobot_arm_h723 | grep -o 'arm_h723_[a-z_]*' | sort -u`
> → 输出 `arm_h723_follower` / `arm_h723_leader`。
>
> ⚠️ 若报 `unknown type 'arm_h723_follower'` ⇒ 100% 是漏了 `discover_packages_path`。
> ⚠️ 若报串口打不开 ⇒ 用 `/dev/ttyACM-leader` / `-follower`，**别写 `ttyACM0`**。

---

## 六、相关文件

| 文件 | 作用 |
|---|---|
| `lerobot_h723/tools/ssh_ubuntu.py` | Windows→Ubuntu 的 SSH/SFTP 工具（probe/run/put/get），文件头记录了坑 ⑤⑥ |
| `lerobot_h723/tools/verify_ubuntu_env.py` | 环境自检（纯软件），记录了坑 ③ |
| `lerobot_h723/examples/probe_both_arms.py` | 两臂姿态只读探测 + 对齐判定 |
| `lerobot_h723/UBUNTU_DEPLOY.md` | 部署记录（远端路径、传输方式、CRLF 处置） |
| `lerobot_h723/README.md` | 中间层设计与已知限制（§七 #16 是从臂速度那条） |

---

## 七、日常使用流程与操作手册（2026-09-30 实机跑通后补充）

### 7.1 现在的链路

```
主臂 H723 ──USB CDC 0x60(读数)──┐
                                ├──► Ubuntu PC（中间层 lerobot_arm_h723）
车端 H723 ◄─USB CDC 0x21(目标)──┘          │
      │                                    │ 每帧一起写进数据集
      └──CAN 1kHz──► 从臂 6×DM 电机        │
                                           ▼
相机1 RealSense D435 (RGB) ──┐      datasets/<repo_id>/
相机2 YUTek USB Cam ─────────┘       ├── data/*.parquet      (action / observation.state)
                                     ├── videos/.../*.mp4    (front / wrist)
                                     └── meta/               (info / episodes / stats)
```

**lerobot 侧只有两个「动作」**：`teleop.get_action()` 读主臂、`robot.send_action()` 写从臂。
`get_observation()` 读从臂 + 两个相机。其余全是 lerobot 自己的循环。

### 7.2 ★ 每次开终端第一件事：加载环境

```bash
source ~/Desktop/h723_lerobot/lerobot_h723/tools/h723_env.sh
```

它会做四件事（都是踩过坑才加的）：

| 做什么 | 为什么 |
|---|---|
| `HF_LEROBOT_HOME=.../h723_lerobot/datasets` | 少写一层 `h723_lerobot` 就会去连 HuggingFace Hub（坑 ⑧） |
| **清掉 `ALL_PROXY` 等代理变量** | `socks://` 让 httpx 直接崩（坑 ⑨） |
| `HF_HUB_OFFLINE=1` | 只读本地数据集；路径写错时给**人话报错**而不是绕去联网 |
| 把 `.venv/bin` 加进 PATH + 定义下面这些便捷命令 | 不用每次敲长路径 |

加载后会打印环境摘要，并定义：

| 命令 | 作用 |
|---|---|
| `h723-verify [数据集]` | **环境 + 数据集自检（不碰机械臂，每次开工先跑这个）** |
| `h723-record` | 一键录制（自动解析相机 + 防撞名 + 限速 0.25） |
| `h723-check` | 数据集结构与数值自检（**不给参数就用上次录的那条**） |
| `h723-analyze` | 跟丢 / 冻结分析（**不给参数就用上次录的那条**） |
| `h723-replay [ep]` | 回放上次录的数据集（★会真的驱动从臂） |
| `h723-last` | 打印上次录制的数据集名 |
| `h723-cams` | **网页版摄像头预览（调焦用）** |
| `h723-probe` | 摄像头探测（列 by-path、实测分辨率帧率） |

> **变量也可以用**：`$H723_FOLLOWER_PORT` = `/dev/ttyACM-follower`，
> `$H723_LEADER_PORT` = `/dev/ttyACM-leader`，
> `$H723_DISCOVER` = `--robot.discover_packages_path=lerobot_arm_h723`（**必带**，见坑 ④）。
> 用变量和写字面量**完全等价**，`h723-verify` 会把展开后的命令打出来给你核对。

### 7.3 采集：命令 + 按键

```bash
h723-record --episodes 30 --episode-time 60 --reset-time 60 --task "把方块从左拿到右"
```

**`--episode-time` 是上限不是定值** —— 真正的边界由你按键决定：

| 按键 | 作用 | 备注 |
|---|---|---|
| `→` 或 **`n`** | **立即结束当前阶段** | 动作做完了按它 |
| `←` 或 **`r`** | 丢弃当前 episode 重录 | **不用重启程序**，这一轮内可反复用 |
| `Esc` 或 **`q`** | 停止录制 | 正常收尾 |

★ **同一个按键也能提前结束「复位等待」** ⇒ 把 `--reset-time 60` 设宽松，复位完按一下 `n` 就走，不用干等。

标准一轮的操作：

1. 起命令 → 屏幕出现 `Keyboard listener started (Right/Left/Esc, or n=next, r=re-record, q=quit)`
2. **按一次主臂板上的 PA15** 让主臂失能（否则拖不动）
3. 摆好起始姿态 → 做完整动作 → **按 `n`**
4. 复位（把物体放回原位）→ 复位完 **按 `n`** 跳过剩余等待
5. 做坏了 → 按 `r` 重录这一条
6. 录够 → 按 `q`

⚠️ **这套按键只在你自己终端里有效**。SSH 非交互执行时日志会写
`Keyboard controls unavailable`，此时**纯靠计时器推进**，无法变长、无法重录。

⚠️ **复位阶段别拖太快** —— 从臂被限速（≈33 °/s）追不上会积累 ~20° 滞后，
进入新 episode 后要花 2 秒补回来（实测数据：ep1 开头 17.7°、ep2 开头 21.2°，
而没有复位阶段在前的 ep0 开头只有 0.47°）。慢一点，或开始前先停 1~2 秒。

#### ★★ 手速上限 —— 这条比什么都重要

从臂物理上限 **≈32~34 °/s**（`max_relative_target=0.2` 已拿到 ≈31.3 °/s，给 0.25 也只到 32.4）。换算成：

| 你要摆的行程 | 最快也要用 |
|---|---|
| 20° | 0.6 s |
| 30° | 1 s |
| 60° | 2 s |
| **120°** | **4 s** |

拖得比这快，目标就会跑到从臂前面好几度，`observation.state` 一直追不上 `action`，
**这种 episode 对模仿学习基本没用**（state 解释不了 action）。

> **实测惨案（2026-09-30 21:14 那条演示）**：30 秒里 J6 跟差最大 **41.05°**、
> J5 最大 **29.94°**，共 **15 个跟丢窗口**，其中多段主臂/从臂单窗口位移 50~140° ——
> 而操作手当时**完全没感觉**，因为屏幕上没有任何反馈。

⇒ 现在从臂会**当场告警**（限频每 2 秒一条，不刷屏）：

```
WARNING ★跟差过大：joint_6 落后 25.4°（阈值 8.6°）—— 操作手拖太快了，
        从臂上限约 33.6°/s；这样录出来的 episode 不宜用于训练。放慢手速……
```

**录的时候看到这条就放慢。** 嫌它烦可以调阈值，别直接关：
`--robot.lag_warn_rad=0.3`（≈17°）。

### 7.4 采集后自检（两条，都别跳）

**不用给路径** —— 它们会自动用「上次录的那条」（`record_h723.py` 把路径记在
`lerobot_h723/.calib/last_dataset.txt`，因为 `repo_id` 永远带时间戳，手写必然找不到）：

```bash
h723-check        # 结构 / 键名 / 逐关节数值
h723-analyze      # 跟丢 / 冻结 / episode 边界
h723-last         # 只想看看上次录的数据集叫什么
```

要检查某个指定的数据集，也可以显式给路径：`h723-check "$HF_LEROBOT_HOME/<数据集名>"`。

`h723-check` 看三处：结论行要 `✅ 数据看起来可用`；`features` 里要有
`observation.images.front` 与 `.wrist`；**你拖过的关节 `action[Jx]` 的 std 必须非 0**。

`h723-analyze` 看两处：`【②】` 里若出现 `B 从臂侧` 窗口（目标在变、从臂不动）要警惕；
`【④】` 的「该段从臂位移」用来区分"数据冻结 / 手停顿 / 从臂追赶"。

### 7.4.1 ★ 标准一次完整演示（复制即用）

```bash
source ~/Desktop/h723_lerobot/lerobot_h723/tools/h723_env.sh

h723-verify                        # ① 起飞前检查（不碰机械臂）
h723-record --episodes 1 --episode-time 60 --reset-time 60 --task "1"
                                   # ② 录。做动作 → 按 n；做坏 → 按 r；结束 → 按 q
h723-check                         # ③ 自检（自动用刚录的那条）
h723-analyze                       # ④ 跟丢分析
h723-replay 0                      # ⑤ 回放 episode 0（★会真的驱动从臂，先清场）
```

⚠️ **别写 `h723-check "$HF_LEROBOT_HOME/1"`** —— `repo_id` 会被自动加时间戳，
实际目录是 `1_20260930_211234` 这种，`$HF_LEROBOT_HOME/1` **不存在**。
免参数形式（靠指针）或 `h723-last` 拿到真名，两条路都不会错。

### 7.5 回放验证（数据能不能被下游用）

```bash
h723-replay 0        # 回放上次录的数据集的 episode 0
```

等价的手写长命令是：

```bash
lerobot-replay \
    --robot.type=arm_h723_follower --robot.port="$H723_FOLLOWER_PORT" \
    $H723_DISCOVER \
    --dataset.repo_id=<数据集名> --dataset.episode=0
```

它把数据集里的 action 重新下发给从臂。**跑通即证明视频编解码、时间对齐、fps 全对**
（实测：598 ticks / 29.84 Hz / 0 超预算）。⚠️ 它会真的驱动从臂走完整条轨迹，先清场。

### 7.6 关键参数速查

| 参数 | 推荐值 | 说明 |
|---|---|---|
| `--episode-time` / `--reset-time` | 60 / 60 | **上限**，实际靠按 `n` 结束 |
| `--robot.max_relative_target` | **0.2** | ≈31.3 °/s（2026-10-13 复测：0.20→0.606 s/31.3 °/s，0.25→0.586 s/32.4 °/s；裸能力 ≈34 °/s）。不加（默认 `None`）或给 0.05 会慢 **2.3~2.4 倍** |
| `--fps` | 30 | 提频对滞后几乎无效（实测 10→30 Hz 只改善 0.1~0.6°） |
| `--robot.camera_*_path` | 见 §7.9 | 用 `by-path`，别用 by-id / 索引 |
| `--robot.lag_warn_rad` | **0.15**（默认） | 跟差告警阈值（rad）；≈8.6°。调大更宽松，`null` 关闭 |
| `--dataset.no_stamp` | **不要加** | 加了反而会撞名，除非脚本自己管时间戳 |

### 7.7 摄像头调焦（网页版，无需图形界面）

```bash
h723-cams          # 然后浏览器打开它打印的 http://192.168.3.169:8080/
```

画面左上角 `focus` 就是**清晰度（拉普拉斯方差）**，**越大越锐利** ⇒
慢慢转镜头让它停在峰值附近。`best` 记住本次最大值，方便来回比对。

### 7.8 本轮新踩的两个坑

#### 坑 ⑧：`HF_LEROBOT_HOME` 少写一层 ⇒ 看起来完全无关的报错

现象：`lerobot-replay` 报 `FileNotFoundError: .../Desktop/lerobot/datasets/.../meta/info.json`，
紧接着又报 `ValueError: Unknown scheme for proxy URL URL('socks://127.0.0.1:7897/')`。

**正确路径是 `/home/nhs/Desktop/h723_lerobot/datasets`**（`lerobot` 只是它下面的子目录，
不是 `datasets` 的父目录）。少写 `h723_lerobot` 一层 ⇒ 本地找不到 ⇒ lerobot 去连
HuggingFace Hub ⇒ 才暴露出第二个问题。

**判据**：看到 `.../meta/info.json: No such file` 就**先检查 `HF_LEROBOT_HOME`**，
不要去查代理 —— 代理只是被顺带触发的。

#### 坑 ⑨：`socks://` 代理会让 httpx 直接崩

- 你的 GUI 终端继承了桌面会话的 `ALL_PROXY=socks://127.0.0.1:7897/`（7897 是 Clash 默认端口）。
  **它不在 `.bashrc`/`.profile`/`/etc/environment` 里**，所以查配置是查不到的。
- **httpx 不接受裸 `socks://`**（只认 `socks5://` / `socks5h://` / `socks4://`）⇒ `ValueError`。
  装 `socksio` **也不解决**（已验证：装了照样崩，因为 scheme 本身不被接受）。
- **唯一可靠的护栏：把代理变量清掉**（`h723_env.sh` 里做了）。
- 附带：`HF_HUB_OFFLINE=1` 单独**挡不住**这个崩溃（报错发生在 httpx 构造 client 时，
  与是否联网无关），但它能把"路径写错"变成一条人话报错
  （`OfflineModeIsEnabled`），所以两个都留着。

### 7.9 已知现象（**不是故障，别去修**）

| 现象 | 说明 |
|---|---|
| J3 / J5 跟随滞后明显大于其他路 | 重力负载导致的伺服特性，约为轻载的 3 倍，**提频无效** |
| 新 episode 开头几秒从臂在"追" | 复位阶段拖太快积累的滞后被 flush，**良性**（见 7.3） |
| 从臂速度上限 ≈32~34 °/s | `max_relative_target=0.2`（≈31.3 °/s）已接近从臂物理极限（≈34 °/s 裸能力）；给 0.25 只多 1 °/s，没必要 |
| 相机 by-path 会变 | 换 USB 口就变名 ⇒ `h723-record` 每次开录前自动重新解析 |
| RealSense D435 插上后要等几秒 | 实测会连续枚举 3 次、中间断开 2 次才稳定 |
| 车端复位会把从臂拉回 0 | 车端固件 `DMmotorTask_Entry` 上电初始化就有 `pos_ctrl(0)` |

### 7.10 当前进度与下一步

| 环节 | 状态 |
|---|---|
| 硬件 / 协议 / 中间层 | ✅ |
| `lerobot-teleoperate` 实机 | ✅ |
| `lerobot-record` 双视角采集 | ✅ |
| 数据集自检（结构 + 跟丢分析） | ✅ |
| `lerobot-replay` 回放 | ✅ |
| **正式采集（同一任务 20~50 条）** | ⬜ **← 现在在这** |
| `lerobot-train` / `lerobot-rollout` | ⬜ |

采集需要键盘控制（变长 + 重录），**只能你在自己的终端里跑**。
录完把数据集目录发我，我跑 `h723-check` + `h723-analyze` 两道自检。
