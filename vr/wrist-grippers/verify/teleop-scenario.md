# 按历史操作节奏复测双腕夹爪

11 月 30 日基线约 6 分 37 秒，包含 100 个有效扳机边沿、33 组间隔不超过 120 ms 的双手同向输入、5 次间隔不超过 800 ms 的同侧反向，以及 9 次持物停稳。[基线与复测数据](../../records/wrist485-20261201/README.md)

## 离线对照

从仓库根目录运行。离线分析使用 Python 标准库。

```powershell
python -B vr/wrist-grippers/verify/teleop_compare.py plan
python -B vr/wrist-grippers/verify/teleop_compare.py plan --output outputs/teleop-plan.json
python -B vr/wrist-grippers/verify/teleop_compare.py compare vr/records/wrist485-20261201/20261201-pico-1 --pico-online --output outputs/pico-1-review
```

`plan` 输出左右手的侧握和扳机提示，标出持物时点。`compare` 默认分析全部观测时段，`--pico-online` 使用首次实际在线至断开的时段。报告保留完整状态暂停和有效侧握暂停，单独标出动作密度、持物或侧握时长差异。复核动作延迟时只纳入能唯一关联输入和启动的事件。

## PICO 现场采集

1. 使用同一副夹爪、摆放位置和测试物。按现场流程启动 Robot、Tool 和 Teleop，进入阻抗并连上 PICO。双爪从空载张开开始，松开双侧侧握。
2. 启动采集，由观察员读提示。按时间轴执行左右开合、快速反向、双手近同时动作和持物。保持夹口周围清空，测试物放稳且人员离开夹持区后再触发。
3. 按提示松开侧握后保留最后约 40 秒观察窗口，记录掉线或通信异常。

采集需在 PC 安装 `paramiko`，在 `known_hosts` 核实并记录 Orin 的主机指纹。Orin 侧需能读取 Apex 服务日志，且具备使用 `sudo` 执行 `tcpdump` 的权限。程序按提示输入该机凭据。`LUNA_HOST`、`LUNA_USER` 配置 SSH，`--orin-ip` 和 `--controller-ip` 指定 `eth0` 上的抓包地址。每次使用新输出目录。

```powershell
python -m pip install paramiko
python -B vr/wrist-grippers/verify/teleop_compare.py capture --output outputs/teleop-firmware-retest
```

`--firmware` 与 `--fixture` 可记录现场读回的两侧固件版本和测试物。`smoke --output outputs/capture-check` 可短时验证采集链路。脚本采集输入和反馈，手柄与实体机器人由现场人员操作。

## Orin 上的实体夹爪复测

按[构建指南](../../README.md#4-构建检查和安装腕部夹爪)编译。`paired_cycles` 使用原厂 SDK，`teleop_replay` 链接带 `Wrist485Receive` 的夹爪专用 SDK。下面的 `work` 指构建指南中使用的临时目录，命令从复制到 Orin 的 `vr` 目录运行。

两个程序均会开合实体夹爪，使用现场控制器地址 `6.6.7.190`。先按现场流程退出遥操，确认 Apex Robot、Tool、Teleop 和其他控制器客户端已释放，双臂待机、双爪空载张开，并在有现场观察人员的交互终端运行。`--help` 可单独检查命令行。

```bash
source /etc/apex/apex_ros_env.sh
"$work/tests/paired_cycles" --released-wrists
ROS_DOMAIN_ID=177 ROS_LOCALHOST_ONLY=1 "$work/tests/teleop_replay" \
  --released-wrists records/wrist485-20261201/timeline.tsv
```

同步程序在左右目标读回通过后同时派发启动，执行闭合及张开各五次。重放程序在隔离 ROS 域复刻 369 个输入变化，包含侧握和头显在线信号，并持续核对实际双臂保持待机。报告中的重放输入来自历史样本，PICO 和真实 Apex 路径需要依照上述现场采集独立验收。
