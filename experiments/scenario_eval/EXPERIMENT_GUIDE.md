# 综合实验运行手册（论文第五章 · 端到端避障评测）

> 每场景 20 回合是实验计划。仓库的 [日志说明](../README.md) 记录了现存回合及其中断情况。以下步骤限隔离的 AirSim 与 PX4 SITL 仿真环境，勿连接实机。示例假定仓库位于 `~/hw-ros2`。
>
> **实验设置**：本次评测为**端到端**链路评测，控制层使用 EGO-Planner 进行 B 样条避障规划。`GOTO_NED` 原语会发布到 `/uav/target_goal`，由规划器生成轨迹后通过 `/uav/planner_cmd_vel_stamped` 跟随。

## 一、依赖检查

运行实验前逐项确认下列条件，表中的状态需要在本地检查。

| 项 | 状态 |
|---|---|
| AirSim Unreal Play 已点击启动 | 待检查 |
| PX4 SITL 已 `make px4_sitl_default none_iris` | 待检查 |
| Micro-XRCE-DDS Agent 已运行 | 待检查 |
| Ollama 推理服务可达，模型为 `qwen2.5-coder:7b` | 待检查 |
| YOLO-World 节点已启动并能发布 `/uav/semantic_targets_world` | 待检查 |
| EGO-Planner（`ego_planner_integration.launch.py` 依赖）已构建 | 待检查 |
| 已 `colcon build --packages-select hw_insight --symlink-install` | 待检查 |
| 深度相机 `/airsim_node/PX4/CameraDepth1/DepthPlanar` 有数据 | 待检查 |

> **AirSim 节点说明**：`planner_integration.launch.py` 内部已 include `airsim_node.launch.py`，**不要再单独起一个 `airsim_ros_pkgs` 终端**，否则两个进程会抢 RPC 端口。

## 二、启动顺序（每跑一个场景重启一次）

按这个顺序开 6 个终端：

```bash
# T1：AirSim（Windows 侧 Play）

# T2：PX4 SITL
cd ~/px4v1.15.2 && make px4_sitl_default none_iris

# T3：uXRCE-DDS Agent
MicroXRCEAgent udp4 -p 8888

# T4：planner_integration —— airsim_node + EGO-Planner + text_command_bridge(planner_mode) + RViz
cd ~/hw-ros2/ros2 && source install/setup.bash
ros2 launch hw_insight planner_integration.launch.py use_rviz:=true

# T5：语义感知链（YOLO + grounding + tf）
cd ~/hw-ros2/ros2 && source install/setup.bash
ros2 launch hw_insight semantic_perception.launch.py \
    texts:="parked car,person" publish_target_goal:=false

# T6：LLM 客户端（实验时用非交互模式：stdin 不打开）
cd ~/hw-ros2/ros2 && source install/setup.bash
ros2 run hw_insight llm_client --ros-args \
    -p llm_provider:=ollama \
    -p ollama_model:=qwen2.5-coder:7b \
    -p ollama_host:=http://127.0.0.1:11434 \
    -p stdin_mode:=false
```

> **注意 1**：实验回合中 LLM 需要一直在线响应 `/uav/nl_input`；不要在 T6 里手动输入指令。
>
> **注意 2**：T5 必须用 `publish_target_goal:=false`，否则感知链发布的 `/uav/target_goal` 会和 `text_command_bridge` 在 GOTO_NED 时发布的目标点抢话题，导致规划器目标抖动。
>
> **注意 3**：开 RViz 后确认占据栅格 (`/ego_planner_node/grid_map/occupancy_inflate`) 和 B 样条 (`/uav/ego_planner/bspline`) 都有显示，再开始跑回合。深度图为空时规划器会原地不动。

## 三、跑场景 A（园区违停，20 回合）

新开一个终端：

```bash
cd ~/hw-ros2/ros2 && source install/setup.bash
ros2 run hw_insight scenario_runner --ros-args \
    -p scenario:=citypark \
    -p num_episodes:=20 \
    -p seed_start:=1000 \
    -p config_path:=$HOME/hw-ros2/experiments/scenario_eval/scenarios.yaml \
    -p output_dir:=$HOME/hw-ros2/experiments/scenario_eval/runs
```

预期：每回合超时阈值为 300 秒，详见 [场景配置](scenarios.yaml)。
runner 会在 `experiments/scenario_eval/runs/citypark_<时间戳>.jsonl` 写入数据。

## 四、跑场景 B（水库禁入区，20 回合）

切换 AirSim 地图到湖面场景（Windows 侧 Stop → 切 Map → Play），然后在 T6 不变的情况下重启 T2/T3/T4/T5（飞控会重新就绪，EGO-Planner 占据栅格也会重置）。再开 runner：

```bash
ros2 run hw_insight scenario_runner --ros-args \
    -p scenario:=lake \
    -p num_episodes:=20 \
    -p seed_start:=2000 \
    -p config_path:=$HOME/hw-ros2/experiments/scenario_eval/scenarios.yaml \
    -p output_dir:=$HOME/hw-ros2/experiments/scenario_eval/runs
```

> 两个场景用不同 `seed_start`（1000 / 2000）避免随机序列重复。

## 五、汇总结果生成 LaTeX 表格

```bash
cd ~/hw-ros2/experiments/scenario_eval
python3 analyze.py runs/citypark_*.jsonl runs/lake_*.jsonl
```

输出包含：
1. 终端表格（人工核对用）
2. LaTeX 行（直接贴进论文 tab:scenario_results）
3. Wilson 95% CI（注释行，论文需要时取用）

加 `--show-failures` 可逐回合查看失败原因。

## 六、单回合调试（可选）

只想跑一回合验证整条链路：

```bash
ros2 run hw_insight scenario_runner --ros-args \
    -p scenario:=citypark \
    -p num_episodes:=1 \
    -p seed_start:=999 \
    -p config_path:=$HOME/hw-ros2/experiments/scenario_eval/scenarios.yaml \
    -p output_dir:=$HOME/hw-ros2/experiments/scenario_eval/runs/_smoke
```

## 七、产出 JSONL 字段速查

每行一个回合，字段对齐第五章日志记录要求：

| 字段 | 含义 |
|---|---|
| `episode_id`, `seed`, `scenario` | 回合标识 |
| `instruction` | 注入到 LLM 的自然语言指令（含本回合采样的检查点坐标） |
| `checkpoints_ned` | 本回合采样的检查点 NED 坐标列表 |
| `altitude` | 巡航高度 |
| `primitives[]` | 已下发原语列表，每条含 action/params/ts/success/detail |
| `tokens[]` | 每次 LLM 调用的 token 用量 |
| `num_primitives` $P_i$ | 实际下发原语总数 |
| `num_success` $S_i$ | 成功执行的原语数 |
| `total_prompt_tokens` $T_i^{in}$ | 输入 token 总和 |
| `total_completion_tokens` $T_i^{out}$ | 输出 token 总和 |
| `total_tokens` $T_i$ | 总 token |
| `completed_takeoff` / `_arrived_all` / `_target_seen` / `_hover_observe` / `_safe_return` | 5 项判定布尔（论文第五章定义） |
| `task_completed` | 5 项全为真才计入 $R_{task}$ 分子 |
| `fail_reason` | 失败时归因（管道分隔多原因） |
| `duration_sec` | 实际回合耗时 |

## 八、常见排障

| 现象 | 排查 |
|---|---|
| runner 报 `AirSim reset 服务不在线` | 确认 T4 (`planner_integration`) 已起来；`ros2 service list \| grep reset` 看是否有 `/airsim_node/reset` |
| 所有回合都 `NO_TAKEOFF` | T2 PX4 是否正常；T4 内的 `text_command_bridge` 日志是否报错；用 `ros2 topic echo /uav/llm_task_status` 看 LLM 是否生成了 TAKEOFF |
| `GOTO_NED` 后无人机原地不动 | EGO-Planner 没收到深度或栅格；RViz 看 `/ego_planner_node/grid_map/occupancy_inflate` 是否更新；`ros2 topic hz /uav/depth_restamped` 应有 ~10Hz |
| `GOTO_NED` 总是超时（HOVER_INCOMPLETE 连锁） | 规划器找不到可行路径；提高 `episode_timeout_sec` 或 `arrival_radius_m`；查 RViz 中 B 样条 `/uav/ego_planner/bspline` 是否被截断或抖动 |
| `TARGET_NOT_DETECTED` 频繁 | T5 YOLO 链检查；`ros2 topic echo /uav/semantic_targets_world` 看是否有目标输出；确认 `publish_target_goal:=false` 没被改 |
| `total_tokens` 全为 0 | llm_client 是否升级到含 token 计量改造的版本 |
| `num_primitives` 漂移很大 | LLM 生成的 plan 重试次数多；查看 `primitives[]` 里有无重复或失败回退 |
| RTL 后下一回合卡住 | PX4 处于 AUTO_LAND 中间态；去 T2 `Ctrl+C` 重启 PX4 SITL，runner 内部的 `_wait_for_px4_ready` 会等 |
| 两个 airsim_node 抢端口 | 不要在 T4 之外再起 `airsim_ros_pkgs`；`pgrep -af airsim_node` 应只看到一个进程 |
