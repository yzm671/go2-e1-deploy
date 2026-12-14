# Go2 E1 部署与仿真

**换到另一台电脑时，请先读 [GO2_DEPLOY.md](GO2_DEPLOY.md)。** 这里包含第 26700 轮的 Go2 平地行走策略、模型参数、离线样本、只读采集程序、C++ 控制器、MuJoCo 场景和回放轨迹。

```bash
git clone --depth 1 https://github.com/yzm671/go2-e1-deploy.git
cd go2-e1-deploy
bash scripts/go2/prepare_e1.sh
```

默认命令只做文件校验和离线测试。若需要安装依赖、运行双进程仿真、在目标机编译或连接设备，按[分阶段说明](GO2_DEPLOY.md)执行。

本策略尚未通过实机验收。原机有过完整的 26 秒回环，也发生过调度迟到导致程序退回被动状态。低速转向跟踪很弱，多因素压力下曾失稳。接机时先做只读检查。在目标机出现非预期退出时不要带动力试跑。

[原始轨迹统计](deploy/robots/go2/config/policy/e1_26700/results/loopback/sim2sim.json) · [依赖与授权](NOTICE.md) · [项目许可证](LICENSE)
