# 辅助工具

[replay_intent.py](replay_intent.py) 使用固定输入，只调用意图规范化、一致性规则、编译和校验函数。它不会发出网络请求或 ROS 消息。若要复核论文数据，请使用[实验目录](../experiments/README.md)。

以下脚本来自论文开发时的 Ubuntu 主目录。为避免与正式实验混淆，保留为独立工具。脚本中的提示词、模型与参数对应当时的试验，不自动随主程序更新。

| 文件 | 用途与前提 |
|---|---|
| [基线](model_probes/baseline_prompt_en.txt)、[优化版](model_probes/final_optimized_prompt_en.txt)、[分析](model_probes/prompt_analysis.md) | 两个可比的提示词快照。原 `optimized_prompt_en.txt` 与基线字节相同，只存一份 |
| [llm_prompt_test.py](model_probes/llm_prompt_test.py)、[compare_prompts.py](model_probes/compare_prompts.py)、[compare_remote.py](model_probes/compare_remote.py) | 早期提示词试验，使用脚本内的固定样例并调用 Ollama |
| [list_ollama_models.py](model_probes/list_ollama_models.py) | 检查预设模型是否可用，会实际请求推理 |
| [latency_test.py](model_probes/latency_test.py)、[latency_compare.py](model_probes/latency_compare.py) | 使用兼容 `/v1/messages` 的接口，后者还向 Groq 发出请求，可能产生费用 |
| [check_yolo_world.py](perception/check_yolo_world.py) | 从已配置的 YOLO-World 根目录运行，使用该目录下的模型、样例图和 CLIP 文件，输出至 outputs |
| [save_yolo_frame.py](perception/save_yolo_frame.py)、[save_yolo_frame_local.py](perception/save_yolo_frame_local.py) | 在仿真 ROS 环境中保存检测画面，分别使用已叠加的图像或在本地叠加。默认写入当前用户主目录 |

推理脚本默认连接 `http://127.0.0.1:11434`，可用 `OLLAMA_HOST` 指定服务根地址。延迟脚本另读 `OLLAMA_API_KEY`，云端比较从环境读取 `GROQ_API_KEY`。请勿将个人端点、令牌或测试截图提交到公共仓库。
