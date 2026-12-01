# 腕部 485 复测证据

| 记录 | 工况 |
| --- | --- |
| [20261130-pico-baseline](20261130-pico-baseline/) | 升级前真实 PICO。含覆盖完整 396.643 秒窗口的 ROS 话题、Apex 摘要日志和软件指纹 |
| [20261201-pico-1](20261201-pico-1/) · [20261201-pico-2](20261201-pico-2/) | 两轮现场 PICO 操作。含 ROS 话题、Apex 摘要日志、软件指纹及网口腕部统计 |
| [20261201-replay-1](20261201-replay-1/) · [20261201-replay-2](20261201-replay-2/) | 历史节奏空载实机重放。含输入与反馈、Apex 适配器日志、按侧结果和网口腕部统计 |
| [静止读回](20261201-static-reads.json) · [逐侧开合](20261201-sequential-cycles.json) · [双爪同步](20261201-paired-cycles.json) | 分阶段实测摘要 |
| [重放时间轴](timeline.tsv) | 首行为总时长（毫秒），其余记录为相对毫秒、信号名和值。来自 11 月 30 日现场输入 |

`topics.jsonl` 保留场景所需的 ROS 值、快照和采集边界。`apex.log` 保留逐侧动作日志和 PICO 心跳超时条目，已移除主机名及进程头。时间戳沿用 Orin 或重放采集时钟。`session.json` 保留软件指纹或重放状态，`wire-summary.json` 保留从原始网口抓包提取的分侧、操作类型和寄存器计数。`observation` 表示完整观测窗口，`pico_online` 表示记录到的第一段在线窗口。网口监听点在 Orin，原始网络抓包与厂家安装包留在私有档案。

从仓库根目录可直接复算近同时输入、快速反向、动作确认和暂停统计。`--output` 将生成的报告写到记录目录之外。

```powershell
python -B vr/wrist-grippers/verify/teleop_compare.py plan
python -B vr/wrist-grippers/verify/teleop_compare.py compare vr/records/wrist485-20261201/20261201-pico-2 --pico-online --output outputs/pico-2-review
```

[测试结论与指标定义](../../history/20261201-wrist485.md) · [程序与现场采集说明](../../wrist-grippers/verify/teleop-scenario.md)
