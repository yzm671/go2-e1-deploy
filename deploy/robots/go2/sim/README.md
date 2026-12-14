# Go2 E1 双进程回环验证

在 Linux x86_64 上运行。go2_loopback 复用 Go2 主程序、状态机和 ONNX 推理实现。go2_mj 是本项目基于宇树 MJCF 编写的无界面 MuJoCo 对端。两个进程使用 Unitree SDK2 的 LowState 和 LowCmd 消息，经 lo、DDS 域 71 和 rt/go2_e1_sandbox 前缀通信。脚本只构建和运行仿真目标，无法通过网卡参数切到实机。禁止把仿真消息桥接到硬件域。仿真端使用固定姿态初始化和合成手柄输入。此验证不覆盖实机与现场网络。

## 复测

已在 Ubuntu 22.04、GCC 11、CMake、Ninja 和 Python 3.10 下编译，使用 Boost program_options、Eigen3、yaml-cpp、spdlog、fmt 开发包，以及本机的 ONNX Runtime 1.22.0 CPU 共享库。先阅读 [Go2 换机部署说明](../../../../GO2_DEPLOY.md)。下面提供手工复测命令，模型、参考轨迹和物理模型已经随仓库提供。

```bash
set -eu
BUNDLE="$PWD/deploy/robots/go2/config/policy/e1_26700"
WORK="$HOME/.cache/go2_sim_20261214"
OUT="$(mktemp -d)"
mkdir -p "$WORK"
if [ ! -d "$WORK/sdk/.git" ]; then
  git clone https://github.com/unitreerobotics/unitree_sdk2.git "$WORK/sdk"
  git -C "$WORK/sdk" checkout --detach b7fec6020eb93d4c059a6edf19905e12a75a8d3d
fi
test "$(git -C "$WORK/sdk" rev-parse HEAD)" = b7fec6020eb93d4c059a6edf19905e12a75a8d3d
test -f "$WORK/mj/mujoco/libmujoco.so.3.5.0" || python3 -m pip install --target "$WORK/mj" --no-deps mujoco==3.5.0
SIM=deploy/robots/go2/sim
cmake -G Ninja -S "$SIM" -B "$WORK/build" -DSDK="$WORK/sdk" -DMJ="$WORK/mj/mujoco" -DCMAKE_CXX_FLAGS="-O1 -g0"
cmake --build "$WORK/build" -j2
ctest --test-dir "$WORK/build" --output-on-failure
bash "$SIM/run.sh" "$WORK/build" "$BUNDLE" "$OUT" faults
bash "$SIM/run.sh" "$WORK/build" "$BUNDLE" "$OUT" nominal
python3 scripts/go2/report_loopback.py "$BUNDLE" "$OUT"
echo "$OUT"
```

最后一步依赖 NumPy，可把输出目录复制回 Windows 后再执行。渲染使用支持中文字体的环境，依赖 numpy、mujoco 3.5.0、imageio-ffmpeg 和 Pillow。可通过 GO2_CJK_FONT 指定字体。

```bash
python3 scripts/go2/render_go2_e1.py "$BUNDLE" --loopback "$OUT"
```

## 解释结果

- run.sh 检查 E1 模型和参数的 SHA-256。固定指令为站立、前进、左移、左转、前进右转、右移、右转、后退、停车。记录从首次收到完整的策略动作开始，持续 26 秒。正常回放以 2 ms 为物理步长，独立进程按墙钟调度，存在正常的运行波动。
- faults 专门检查计数冻结、退回被动状态、重新进入策略以及无效四元数。注入故障后物理状态保持固定，用于测试消息处理与状态切换。不能据此推断失去控制后机器狗仍能站稳。
- sim2sim.json 中每个阶段去掉前 0.5 秒再算均值。接收频率按仿真端收到的命令计数估算。age 是取用时距最近一次接收的时间。两者均不直接表示硬件时延。
- SDK 接收回调仅更新收件缓存。Go2 的 50 Hz 推理与 1 ms 状态机调度在同一线程中进行，消除了原先两个线程交叉读写动作的问题。推理会占用状态机时间，部署机调度与抖动仍须测量。超过一个策略周期的迟到、无效消息或目标越界会触发被动状态。关节界限取自仿真 MJCF，不能代替真实设备规格。
- 新的 Go2 主程序检测到其他命令发布者时退出，不会尝试释放其他控制程序。状态机退出时先等待周期线程完成。此目录中的流程不运行硬件入口。
