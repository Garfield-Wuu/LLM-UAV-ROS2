# LLM-UAV-ROS2

**基于自然语言的低空无人机自主飞行决策方法研究** · 硕士论文工程

“看一下前面有没有车”和“飞到那辆车附近”只差几个字，执行后果却不同。前者应该返回观测结果，后者还需要定位目标、规划运动并检查是否抵达。这个项目研究的是，如何把一句自然语言转换成可以逐步检查、执行和复盘的任务。

原型运行在 ROS 2 Humble、AirSim 和 PX4 SITL 仿真环境。可以用 Ollama 在本地做模型推理，也保留了 Groq 接口。**范围限于仿真研究**。仓库含能发出控制指令的节点，部分路径会自动插入起飞动作。请勿连接实机。只想了解论文方法，可以从下面的离线示例开始。

## 先看一个可运行的例子

在仓库根目录用 Python 3.10 或更高版本运行。三条命令只用标准库，不连接模型、ROS 或飞控。

```bash
python3 tools/replay_intent.py
PYTHONPATH=ros2/src/hw_insight python3 -m unittest discover -s ros2/src/hw_insight/test -p test_intent_pipeline.py
python3 experiments/verify_results.py
```

第一条命令固定一个**示例模型输出**，让同一份 `visual_goto` 槽位分别遇到问句和移动指令。观察一致性检查如何改变决定，再看缺少信息时的回退。第二条验证单步意图链，第三条用已归档的真实回复重算实验表。

## 从输入到反馈

```mermaid
flowchart LR
  A["自然语言 + 遥测"] --> L["LLM 客户端"]
  L -->|intent| I["槽位检查与编译"]
  L -->|action| P["动作提取与计划分发"]
  I --> B["ROS 2 指令桥"]
  P --> B
  B -->|SEARCH| S["视觉观测"]
  B -->|FIND_AND_GOTO| S
  S -->|观测结果或目标位置| B
  B -->|运动任务| F["速度控制或 EGO 规划"]
  F --> X["PX4 SITL + AirSim"]
  X -->|遥测与状态| A
```

- **任务表达**。单步模式让小模型提取意图、方向、距离和目标，由代码编译动作。多步模式接收动作或计划，做结构提取、别名转换和逐步校验。两条路径的约束不同。
- **执行反馈**。指令桥根据里程计、视觉结果、状态和超时处理任务。模型不参与高频姿态控制。AeroMind 界面展示模型输出、状态和图像，方便定位失败的环节。
- **端侧方向**。把推理服务放在本机、把可确定的转换留给程序，是当时的设计选择。[决策链与端侧部署](docs/decision-loop.md) 用今天的 agent harness 视角重读这部分工程，并区分原有能力和后续设想。

## 结果能说明什么

2026 年 6 月的离线实验把 80 条英文任务交给 4 个模型，每个模型每条采样一次。下面三列都以 80 条为分母。直接解析和分级提取使用同一批回复，都检查动作名称是否在白名单中。

| 模型 | 直接解析通过 | 分级提取通过 | 动作名称和顺序完全匹配 |
|---|---:|---:|---:|
| Qwen3 8B | 77 | 78 | 71 |
| Ministral 3 8B | 0 | 70 | 69 |
| Phi-4-mini 3.8B | 0 | 75 | 55 |
| Qwen2.5-Coder 7B | 3 | 80 | 77 |

例如，Qwen2.5-Coder 的 77 条回复带有 Markdown 代码围栏。分级提取恢复了可解析结构，仍有 3 条动作序列不匹配。**77/80 只评价原语名称和顺序**，没有检查坐标、速度等参数，也不能换算为飞行成功率。[实验原表与局限](experiments/0608_final_results/RESULTS.md)

端到端证据要另外看。仓库保存的园区和湖面场景正式日志共 3 条，1 条人为中断，其余两条分别完成 3/8 和 3/6 步，均未完成整项任务。这些是现存日志的结果，不能推断未归档的回合。[数据来源、早期对照与复核方法](experiments/README.md)

## 项目导航

| 想了解的内容 | 入口 |
|---|---|
| 模型如何输出意图、如何纠错 | [决策链](docs/decision-loop.md) · [ROS 2 核心代码](ros2/src/hw_insight/hw_insight/) |
| 13 个动作、输入字段和坐标系 | [指令协议](ros2/src/hw_insight/COMMAND_PROTOCOL.md) · [消息接口](ros2/src/hw_interface/) |
| 如何还原运行环境 | [Windows AirSim 复现指南](docs/airsim.md) · [Ubuntu 与 ROS 2 依赖](docs/simulation.md) · [外部组件补丁](setup/patches/) |
| 如何查看决策过程 | [AeroMind WebUI](webui/README.md) |
| 数据集、脚本和历史实验 | [实验索引](experiments/README.md) · [辅助工具](tools/README.md) |
| 飞控链、历史设计和联调记录 | [自然语言到 PX4](ros2/src/hw_insight/docs/NATURAL_LANGUAGE_TO_PX4_PIPELINE.md) · [文档地图](ros2/src/hw_insight/docs/DOCUMENTATION_INDEX.md) |

## 版本与许可

保留原有开发历史。整理版补齐了 Ubuntu 工作区中的六月实验、场景运行器、指令桥和独立前端，增加了离线检查，并修正了部分运行默认值。原始实验数据没有用整理后的程序重新采集。历史说明中的路径、模型名和完成状态以其记录时间为准。

原项目声明 MIT。第三方包、模型、地图、校徽等材料的许可各自独立。
