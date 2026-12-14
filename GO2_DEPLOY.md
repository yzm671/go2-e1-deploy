# Go2 E1 换机与实机部署

**给接手的同学和 Codex**　从本文开始，使用 `main` 分支的 **E1 第 200 轮，累计 26700 轮**。目标是先在新电脑复核同一份策略，再接实机。无需训练服务器、训练密钥、原始日志目录或 Isaac Lab。本文各段按顺序单独执行。离线验证、只读采集和带动力控制分开进行。

**当前边界**　原电脑跑通了 Isaac Lab → ONNX → C++ 状态机 → SDK2 DDS → MuJoCo。未验证现场 Go2 的固件、控制权限、通信、急停或行走。即使自检全绿，也要由现场负责人核实设备、控制权和保护措施。接手的助手可先完成第 1～3 节。只在现场明确了设备及网卡后做第 4 节。第 5 节由现场人员单独操作，不要把实机启动加入准备脚本、开机项或自动重试。

## 1. 从 GitHub 拉取

仓库已公开，可匿名拉取。若仓库已存在，先核对本地修改，避免覆盖未提交的工作。

```bash
git clone --single-branch --branch main https://github.com/yzm671/go2-e1-deploy.git go2-e1
cd go2-e1
git branch --show-current
git rev-parse HEAD
```

已有此分支的干净工作区可用 `git pull --ff-only origin main`。本仓库只保留 Go2 部署相关内容。模型和资源在普通 Git 里，不需要 Git LFS 或 GitHub 令牌。

## 2. 第一条命令只做离线检查

在仓库根目录用 Bash 执行。优先使用现场已有的 Python 环境。

```bash
uname -sm
python3 -V
bash scripts/go2/prepare_e1.sh
```

脚本校验 31 个文件的 SHA-256，检查默认策略和初始状态，然后用 1300 帧仿真样本复核观测与动作。预期 `steps=1300`、`max_obs ≤ 1e-5`、`max_action ≤ 1e-4`，末尾出现 `Offline checks passed`。模拟断流、计数冻结、倒退和坏 IMU 时输出拒绝原因是预期行为。此步骤不需要 SDK、GPU 或机器狗。

如缺包，在自己的虚拟环境中补齐 `numpy PyYAML onnxruntime==1.22.0`。可用 `PYTHON=/绝对路径/python bash scripts/go2/prepare_e1.sh` 指定解释器。校验失败先恢复对应版本文件，勿改校验值绕过检查。

| 文件 | 用途 |
|---|---|
| [config.yaml](deploy/robots/go2/config/config.yaml) | 初始状态 Passive、起立轨迹、按键和 E1 的相对路径 |
| [policy.onnx](deploy/robots/go2/config/policy/e1_26700/exported/policy.onnx) | 45 维观测、12 维动作，50 Hz，模型 SHA-256 以 1608070f 开头 |
| [deploy.yaml](deploy/robots/go2/config/policy/e1_26700/params/deploy.yaml) | 映射、默认关节角、动作缩放和增益，文件 SHA-256 以 4c7d6870 开头 |
| [SHA256SUMS](deploy/robots/go2/config/policy/e1_26700/SHA256SUMS) | 模型、参数、仿真资产及参考记录的完整摘要 |
| [go2_shadow.py](scripts/go2/go2_shadow.py) | 只订阅状态，使用零速度指令做本地推理，无电机发布器 |
| [main.cpp](deploy/robots/go2/main.cpp) | C++ 入口。实机程序启动后即可能发布低层指令 |
| [回放轨迹](deploy/robots/go2/config/policy/e1_26700/results/loopback/trace.npz) · [结果](deploy/robots/go2/config/policy/e1_26700/results/loopback/sim2sim.json) | 原电脑 26 秒回环记录，供新电脑对照 |

## 3. 新电脑复核仿真和编译

当前 C++ 路径针对 **Linux x86_64**，已用 Ubuntu 22.04、GCC 11 和 ONNX Runtime 1.22.0 验证。若是 Jetson、Go2 机载 ARM64 或 Windows 原生环境，先确认目标平台和依赖库架构。不要直接运行 x86_64 控制程序。WSL 可用来做离线验证，实机网口与实时性要另行核实。

仓库提供 ONNX Runtime 头文件，C++ 共享库由本机提供。脚本默认查找当前 Python 环境中 `onnxruntime==1.22.0` CPU 版的库。若另有同版本 Linux 库，设 `GO2_ORT_LIBRARY` 为 `libonnxruntime.so.1.22.0` 的完整路径即可，无需改当前 Python 环境。

已安装环境先检查 CMake、C++17、Boost program_options、Eigen3、yaml-cpp、spdlog、fmt、flock 和 timeout。需要 [Unitree SDK2](https://github.com/unitreerobotics/unitree_sdk2/tree/b7fec6020eb93d4c059a6edf19905e12a75a8d3d) **源码目录**，内含 lib/x86_64 和 thirdparty/lib/x86_64。优先将 SDK 指向现有检出。若没有，以下命令只在新目录下载，不切换已有 SDK 的版本。

```bash
export SDK="${SDK:-$HOME/.cache/go2_sim_20261214/sdk}"
if [ ! -e "$SDK" ]; then
  mkdir -p "$(dirname "$SDK")"
  git clone https://github.com/unitreerobotics/unitree_sdk2.git "$SDK" &&
    git -C "$SDK" checkout --detach b7fec6020eb93d4c059a6edf19905e12a75a8d3d
fi
git -C "$SDK" rev-parse HEAD
```

核对上面的版本。仿真使用 MuJoCo 3.5.0。若当前环境没有，可在独立环境安装 `python3 -m pip install mujoco==3.5.0`。脚本会从 Python 环境定位 MuJoCo，也可指定 `MJ` 为同时包含 `libmujoco.so.3.5.0` 和 `include/` 的目录。

```bash
bash scripts/go2/prepare_e1.sh all
```

此命令依次执行离线检查、仿真编译与单测、故障回环、26 秒正常回环，最后**只编译链接**实机入口。任一步失败都会停止，不能据此认定后续步骤已经完成。仿真固定使用 lo、DDS 域 71 和专用主题。不会启动实机程序。只复测仿真可用 `sim`，只编译实机入口可用 `build`。具体见[双进程说明](deploy/robots/go2/sim/README.md)。

核查终端中的 `valid_reentry=1`、`completed=26s` 和 `Built only`。检查新生成的 `go2-local/loopback.*/sim2sim.json`、`nominal.ctrl.log` 和 `faults.mj.log`。若出现异常退出、越界、倾倒、超时或缺包，先保留日志排查。参考回放以原始轨迹保存。按下方命令导出视频，依赖 Python 的 mujoco、Pillow、imageio-ffmpeg 及可用的中文字体。要看这台电脑新跑的结果，将 `--loopback` 传入的目录改为本次输出目录即可。

```bash
BUNDLE="$PWD/deploy/robots/go2/config/policy/e1_26700"
mkdir -p go2-local/reference
cp "$BUNDLE/results/loopback/"{trace.npz,sim2sim.json} go2-local/reference/
# Linux 上请将 GO2_CJK_FONT 设置为本机中文字体文件的路径
python3 scripts/go2/render_go2_e1.py "$BUNDLE" --loopback go2-local/reference
```

不要在版本控制的模型原目录运行会重写参考数据的 Python 仿真脚本。

## 4. 接机后的第一轮只读

确认机型、固件、低层权限以及现场使用的专用有线接口。核对现场网络只有目标机器人，保持机器人受控静止。先看网卡和 [SDK2 Python 环境](https://github.com/unitreerobotics/unitree_sdk2_python)，不要凭示例地址或网卡名猜测。

```bash
ip -br link
ip -br address
python3 -c 'from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelSubscriber'
```

在已核实的 Linux 电脑、同一 Bash 会话中执行。输入的是**电脑上的网卡名**。这步订阅域 0 的 `rt/lowstate`，不会请求释放运动服务，也不发送 `rt/lowcmd`。

```bash
read -r -p '已核实的 Go2 专用网卡名: ' GO2_IFACE
export GO2_IFACE
BUNDLE="$PWD/deploy/robots/go2/config/policy/e1_26700"
mkdir -p go2-local
LOG="go2-local/static-$(date +%Y%m%d-%H%M%S).jsonl"
if [ -n "$GO2_IFACE" ] && [ "$GO2_IFACE" != lo ] && ip link show dev "$GO2_IFACE"; then
  python3 scripts/go2/go2_shadow.py "$BUNDLE" --interface "$GO2_IFACE" --seconds 15 --log "$LOG" &&
    cat "${LOG%.jsonl}.summary.json"
fi
```

先核对汇总和原始记录。本次 15 秒采集在正常调度时约有 750 份推理记录，SDK 回调次数可能更多。设备计数应持续前进，姿态、静止角速度、关节位置和速度应与实物一致。SDK 顺序为右前、左前、右后、左后，每腿依次为髋外展、大腿、小腿。检查回调间隔、重复计数、数据年龄及推理耗时，尤其注意与 20 ms 策略周期相比的长尾。回调间隔不能直接当作电机时延，计数增量也不能直接当作丢包数。

无状态、数据冻结、计数倒退、方向错误或无有效汇总时先排查。不要进入带动力控制。只读脚本不验证 C++ 的所有 CRC、遥控器与控制权检查。日志保留在忽略目录 `go2-local/`，不要把现场记录随手提交到 GitHub。

## 5. 带动力试验只由现场负责人启动

**启动实机程序即进入可能向电机发送指令的阶段。** 控制器在 Passive 状态也会发阻尼命令。退出进程、切回 Passive 和设备独立急停是三件不同的事，切回被动状态可能失去站立支撑。

现场负责人逐项确认后再继续。

- [ ] 已根据实际型号和固件确认允许低层控制，核对 SDK、CRC、关节限位、站姿与遥控器映射。代码里的关节范围取自仿真模型，不能证明硬件适用。
- [ ] 已按[宇树部署说明](https://github.com/unitreerobotics/unitree_rl_lab#sim2real)和[官方 Go2 示例](https://github.com/unitreerobotics/unitree_sdk2/blob/b7fec6020eb93d4c059a6edf19905e12a75a8d3d/example/go2/go2_stand_example.cpp)确认板载运动服务与其他发布者已交接，明确如何恢复。当前程序只监听约 500 ms 检查已有命令源，不自动关闭原控制器，也不能保证独占。出现冲突先退出并查清来源。
- [ ] 已按设备和实验室规程完成独立停机方式、现场保护支撑、防跌落与隔离检查，操作人员清楚异常时如何停机。不要让人员站在可能的运动范围内。
- [ ] 已复核第 2～4 节。记录当前 Git 提交、控制机型号、网卡、固件、SDK 版本和只读结果。若出现持续抖动、超时或异常退出，先暂停排查。不要为通过测试而放宽超时、限位或校验。
- [ ] 已确认这是受保护的首次现场试验。摇杆回中，操作者在场，使用本地前台终端，不允许断线后无人值守继续运行。

下行是**实机入口**，仅在上述条件都落实并决定开始时由现场人员执行。沿用第 4 节核实的接口。在仓库根目录执行，不要移动二进制文件。若换了 shell，请重新核实接口。

```bash
./deploy/robots/go2/build/go2_ctrl --network "${GO2_IFACE:?请先核实并设置网卡名}"
```

程序应显示 `Policy directory` 指向 `deploy/robots/go2/config/policy/e1_26700`，初始状态为 `Passive`。实际配置参见 [Go2 状态机](deploy/robots/go2/config/config.yaml) 和 [策略实现](deploy/robots/go2/src/State_RLBase.cpp)。

| 现场动作 | 本分支映射与观察重点 |
|---|---|
| 起立 | Passive 下按住左扳机 LT（L2）再按 A，进入 FixStand。等约 2 秒插值结束，确认姿态、关节方向与支撑状况。 |
| 策略接管 | 站稳且摇杆回中，单按 Start 进入 Velocity。先只观察零速度站立。出现异常立即按现场预案停止。 |
| 首次移动 | 零指令稳定后才做很短的低速直行并回中停车。左摇杆前后和左右分别对应前后与横移，右摇杆横向控制转向。逐项确认，先避免急转、反向和叠加扰动。 |
| 正常结束 | 按现场规程先使机身得到支撑。FixStand 或 Velocity 下 LT（L2）加 B 请求退回 Passive。核实状态、停止程序并由现场人员确认控制权归属。不要用软件按键代替独立急停。 |

## 6. 已知差距和下一次记录

原电脑一次 26 秒回环完成 13000 个物理步，最大倾角 3.42°。前进目标 0.45 m/s，实测 0.291 m/s。左转目标 0.60 rad/s，实测 0.309 rad/s。该机仿真端命令接收约 756 Hz，控制程序目标调度周期 1 ms，策略 50 Hz。接收频率和主机调度均不是实机电机延迟。

- [同指令对照](deploy/robots/go2/config/policy/e1_26700/results/matched.csv)中，Python MuJoCo 的 ±0.20 rad/s 原地转向仅达到目标的约 2%～4%。足底扭转阻力对结果影响较大，尚未做实机校准。切勿按仿真比例放大摇杆或增加增益。
- [复合压力测试](deploy/robots/go2/config/policy/e1_26700/results/summary.csv)中，低摩擦、负载、驱动能力下降、延迟和 IMU 偏置叠加时 E1 在约 13.78 秒失稳。首轮不在实机上复现这类压力。
- 在原机 WSL 用独立目录重跑时，出现过多次提前退出。其中一次仿真端相邻两步间隔为 39.2 ms，控制器随后记录到 35.84、23.79 和 20.73 ms 的调度迟到。这些试验中有正常回环提前退出，故障回环和实机入口单独编译通过。改变 CPU 绑定的诊断也有一次超时，未证明能解决问题，仓库保留原调度与 20 ms 保护。若看到 `Velocity scheduler missed`，先看同目录 `nominal.ctrl.log`、`nominal.mj.log` 和 `nominal.csv` 的 wall、age_ms 列，排查部署机调度、系统负载与通信。不能凭一次完成的回放认定周期可靠。在目标电脑上若仍发生非预期退出，停在离线阶段，保留日志，不带动力尝试。
- 返回给接手同学的记录包括 Git 提交、系统和 CPU 架构、依赖版本、离线与仿真结果、只读汇总和现场现象。实测行走速度需要外部参考或独立里程计。先区分控制链路问题和模型问题，再决定是否补做域随机化微调。
