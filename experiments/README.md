# 实验记录与复核

这里保存了三批实验。六月的解析实验测量模型输出能否转成原语序列，场景实验另外检查仿真执行结果。两者分母不同，请分开引用。

| 目录 | 研究问题 | 保存的证据 |
|---|---|---|
| [llm_decision_eval](llm_decision_eval/PROTOCOL.md) | 早期三模型对照，检查指令格式、关键参数与任务执行 | 每模型 50 条离线任务，在线评估每组 20 回合，见[早期汇总](llm_decision_eval/results/table_5_1.csv) |
| [0608_final_results](0608_final_results/RESULTS.md) | 对同一条模型回复，直接解析和分级提取各能恢复多少指令 | 4 个模型各 80 条英文任务，每条只采样一次。主表来自 [6 月 9 日 CSV](0608_final_results/results/summary_20260609_105507.csv) |
| [scenario_eval](scenario_eval/EXPERIMENT_GUIDE.md) | 园区违停与湖面巡查能否完成端到端闭环 | [园区](scenario_eval/results/citypark_20260617_034122.jsonl) 1 条，[湖面](scenario_eval/results/lake_20260618_105819.jsonl) 2 条，另存一次冒烟测试 |

## 离线复核

从仓库根目录执行，只需 Python 3.10+ 标准库，无需模型、网络、ROS 或仿真器。

```bash
python3 experiments/verify_results.py
python3 experiments/scenario_eval/analyze.py experiments/scenario_eval/results/*.jsonl --show-failures
```

第一条命令把六月的 320 条输出与任务集、汇总 CSV 对齐，重跑当时的两种解析逻辑，再核对三个场景日志条目的计数、完成标记和 token 合计。校验失败会以非零状态退出。脚本不重新推理，也没有重新执行飞行任务。第二条命令汇总传入的日志，默认保留异常中断的条目。

## 怎样理解场景日志

园区记录的 8 步里有 3 步成功，湖面第一回合的 6 步里有 3 步成功。两条记录均未满足目标确认和安全返航条件。湖面第二回合在下发动作前被手动中断。合并三行日志可得 **6/14 步成功，0/3 行标为完成**。剔除中断后是 0/2 回合完成。这点数据无法估计系统的总体可靠性。每场景 20 回合是手册中的实验计划，现存文件没有覆盖全部回合。

## 要重新采集时

- 六月的两个推理脚本默认访问本机 Ollama，完整服务地址可通过 `OLLAMA_HOST` 指定。运行 `0608_final_results/run_experiment.py` 会发出真实模型请求，新结果写入 `0608_final_results/runs/<时间戳>/`。测试提示、采样设置和原语定义见[采集脚本](0608_final_results/run_experiment.py)。
- 使用 [场景手册](scenario_eval/EXPERIMENT_GUIDE.md) 的命令前，请确认连接的是隔离的 AirSim 和 PX4 SITL 仿真环境。新日志写入 `scenario_eval/runs/`。保留原始归档便于回查。
