# 自然语言 → PX4 飞行执行：系统工作流与数据流汇报稿

> **适用对象**：组会汇报、论文方法章节提纲、新成员 onboarding
> **代码仓库**：`hw_insight`（ROS 2 Humble + PX4 SITL + AirSim）
> **关联文档**：[`SYSTEM_ARCHITECTURE.md`](SYSTEM_ARCHITECTURE.md)、[`COMMAND_PROTOCOL.md`](../COMMAND_PROTOCOL.md)、[`README_text_command_test.md`](../README_text_command_test.md)

---

> 本文保留研究期间的技术说明。运行参数以[仿真指南](../../../../docs/simulation.md)和代码为准。数据口径见[实验索引](../../../../experiments/README.md)。

## 1. 一句话结论

用户用自然语言描述任务后，系统**不让大模型直接控飞**，而是经过 **「语义理解 → 结构化 JSON 动作协议 → 安全校验 → 速度/航点规划 → PX4 Offboard」** 五级流水线；飞控姿态与底层稳定始终由 **PX4** 负责，LLM 只产出白名单内的 **13 种 action**（或 intent 槽位再编译为 action）。

---

## 2. 系统分层总览

```mermaid
flowchart TB
    subgraph L1["L1 任务理解（决策层）"]
        IN["stdin / /uav/nl_input"]
        LLM[llm_client]
        GUARD[consistency_guard]
        COMP[command_compiler]
        SAFE[safety_validator]
        UC["/uav/user_command JSON"]
        IN --> LLM
        LLM -->|intent| GUARD --> COMP --> SAFE --> UC
        LLM -->|action| A["提取 JSON、归一别名、校验参数"] --> UC
    end

    subgraph L2["L2 语义感知（可选）"]
        TQ["/uav/target_query"]
        YOLO[yolo_world_detector]
        GND[target_grounding_node]
        TF[semantic_target_tf_node]
        STW["/uav/semantic_targets_world"]
        TQ --> YOLO --> GND --> TF --> STW
    end

    subgraph L3["L3 位姿与坐标"]
        ODOM["/fmu/out/vehicle_local_position NED"]
        BR[odom_ned_to_enu_node]
        ENU["/uav/odom_enu + TF world"]
        ODOM --> BR --> ENU
    end

    subgraph L4["L4 任务执行（规划/翻译）"]
        TCB[text_command_bridge 10Hz]
        KV["/hw_insight/keyboard_velocity"]
        UC --> TCB
        STW --> TCB
        TCB --> KV
    end

    subgraph L5["L5 飞控执行（物理层）"]
        MV[move_velocity 10Hz]
        PX4[PX4 Offboard SITL]
        AS[AirSim]
        KV --> MV --> PX4 --> AS
    end

    TELE["/uav/llm_task_status TELEMETRY"]
    TCB --> TELE
    TELE -.-> LLM
```

| 层级 | 节点/模块 | 职责 | 论文定位 |
|------|-----------|------|----------|
| L1 | `llm_client` + 解析/编译/安全 | 自然语言 → 可执行 JSON | **核心贡献** |
| L2 | `semantic_perception.launch` | 开放词汇检测 + 世界坐标目标 | 支撑能力 |
| L3 | `odom_ned_to_enu_node` | NED↔ENU、TF | 工程基线 |
| L4 | `text_command_bridge` | 动作 → 连续速度 setpoint | 执行翻译层 |
| L5 | `move_velocity` | Offboard 心跳 + 安全闸门 | PX4 接口 |

---

## 3. 端到端主链路（语言飞控，必启）

### 3.1 时序图

```mermaid
sequenceDiagram
    participant U as 用户
    participant LC as llm_client
    participant LLM as Groq/Ollama
    participant TCB as text_command_bridge
    participant MV as move_velocity
    participant PX4 as PX4 SITL

    U->>LC: 自然语言 / JSON / /uav/nl_input
    LC->>LC: 规则快路径 / 离线门 / Auto-TAKEOFF
    alt parser_mode=intent（默认）
        LC->>LLM: intent 槽位 Prompt
        LLM-->>LC: JSON intent
        LC->>LC: normalize → guard → compile → validate
    else parser_mode=action（兼容）
        LC->>LLM: 12 action 直出 Prompt + 遥测
        LLM-->>LC: action/plan JSON
        LC->>LC: _extract_json_robust → 别名/限幅
    end
    LC->>TCB: publish /uav/user_command
    TCB->>TCB: parse → apply_command → 10Hz 控制律
    loop 10 Hz
        TCB->>MV: HWSimpleKeyboardInfo 速度
        MV->>PX4: TrajectorySetpoint + Offboard heartbeat
    end
    TCB-->>LC: /uav/llm_task_status TELEMETRY
```

### 3.2 各阶段输入/输出

| 阶段 | 输入 | 输出 | 关键文件 |
|------|------|------|----------|
| ① 采集 | 终端 stdin、`/uav/nl_input` | 文本队列 | `llm_client.py` |
| ② 上下文 | `/uav/llm_task_status` TELEMETRY | 武装/相位/位置/当前 command | 同上 `_on_status` |
| ③ 推理 | System+User Prompt | 原始字符串（可能含 markdown/think） | `_call_groq` / `_call_ollama` |
| ④ 鲁棒提取 | 原始 LLM 文本 | `dict`（intent 或 action/plan） | `_extract_json_robust` |
| ⑤ 语义守卫 | intent + 用户原文 | 修正后 intent + 原因列表 | `consistency_guard.py` |
| ⑥ 动作编译 | intent | `{"action","params"}` | `command_compiler.py` |
| ⑦ 安全校验 | action JSON | 限幅后命令 + warnings | `safety_validator.py` |
| ⑧ 发布 | 校验通过命令 | `/uav/user_command` | `_publish_cmd` |
| ⑨ 桥接执行 | user_command | `/hw_insight/keyboard_velocity` | `text_command_bridge.py` |
| ⑩ PX4 | 速度 setpoint | Offboard 飞行 | `move_velocity.py` |

---

## 4. L1 详解：提示词 → 大模型 → 鲁棒提取

### 4.1 双解析模式（`parser_mode` 参数）

| 模式 | 默认值 | LLM 输出形态 | 后续处理 |
|------|--------|--------------|----------|
| **intent** | ROS 参数默认 | 语义槽位 JSON（无 action 名） | `normalize_intent` → `guard_intent` → `compile_intent` → `validate_command` |
| **action** | 交互菜单默认 | 直接 `action` / `plan` JSON | `_extract_json_robust` → 别名归一 → 参数 schema 限幅 |

**设计动机（论文可写点）**：小模型直接生成飞控 action 易幻觉坐标/符号；intent 模式把「语义」与「飞控参数」解耦，由确定性代码完成 NED 符号、duration 估算与动作映射。

### 4.2 Intent 模式 Prompt 结构

- **System**（`llm_intent_parser.INTENT_SYSTEM_PROMPT`）：只允许 12 类 `intent`；固定字段 schema；区分 `visual_search`（只看不飞）与 `visual_goto`（要移动）；`query` 规范为 YOLO 短标签（如 `red,person`）。
- **User**：`用户输入：{text}` + `当前状态：{telemetry_context}`（相位、高度、航向、当前 command）。

### 4.3 Action 模式 Prompt 结构

- **System**（`llm_client._SYSTEM_PROMPT_TEMPLATE`）：提供原语的 JSON 示例；机体相对/NED 符号规则；安全边界 `{max_altitude}`、`{max_speed}`；嵌入实时遥测块。
- **Groq**：`response_format: json_object`，强制 JSON。
- **Ollama**：`format: json`；DeepSeek-R1 等模型的 reasoning 块由 `_extract_think` 剥离后再解析。

### 4.4 鲁棒 JSON 提取（三层策略）

实现：`llm_client._extract_json_robust`

1. **S1**：去 markdown 围栏 / think 块后直接 `json.loads`
2. **S2**：扫描所有平衡 `{...}` 子串，按长度降序尝试解析，且须含 `action` / `plan` / `intent` 键
3. **S3**：正则兜底匹配单条 action 或 plan 数组

提取失败时：**intent 模式** 发布 `HOVER`；**action 模式** 终端报错不发布危险动作。

### 4.5 不经过 LLM 的确定性路径

| 路径 | 触发条件 | 行为 |
|------|----------|------|
| 规则快路径 | 「起飞」「返航」「左飞5米」等 | `_parse_direct_flight_command` 直接生成 action |
| JSON 透传 | 输入以 `{` 开头且 action 合法 | 跳过 LLM，直接 `_publish_cmd` |
| 多步 plan | `{"plan":[...]}` | 顺序发布，`_wait_command_done` 等上一步 TELEMETRY 完成 |
| 离线安全门 | 3s 无 TELEMETRY | 非 RTL/LAND/HOVER/EMERGENCY_STOP 拦截；`!` 前缀可强制 |
| 地面自动起飞 | `flight_phase=GROUND` 且为移动类 action | 先 `TAKEOFF`，原命令入队后续执行 |

### 4.6 安全与一致性层（独立于 LLM）

```text
用户原文 + LLM intent
    → consistency_guard.guard_intent     # 指代消解、视觉问句降级、方向纠错
    → command_compiler.compile_intent    # intent → action + params（确定性）
    → safety_validator.validate_command  # 高度/速度/位移/时长限幅
    → llm_client._publish_cmd            # 发布前再次检查离线门
```

`visual_query.simplify_visual_query` 在 guard 与 validator 中二次简化检测 query，避免「person wearing red clothes」类长短语进入 YOLO。

---

## 5. 动作协议：系统内部的「飞行脚本」

LLM 产出的不是 PX4 脚本文件，而是 **`COMMAND_PROTOCOL.md` v2.2 定义的 JSON 动作**，共 **13 个 action**，由 `text_command_bridge` 解释为连续速度控制律。

| action | 含义 | bridge 内部行为概要 |
|--------|------|---------------------|
| `TAKEOFF` | 起飞到高度 | ARM 触发速度 + 高度 P 控制 |
| `LAND` | 降落 | 大正 vz → move_velocity 触发 AUTO_LAND |
| `HOVER` | 悬停 | 零速度；可带 duration |
| `MOVE_VELOCITY` | 定时机体/世界速度 | 机体 vx/vy 旋转到 NED |
| `MOVE_REL` | 相对位移 | 转为 vx=dx/duration 的 MOVE_VELOCITY |
| `GOTO_NED` | 绝对 NED 航点 | P 控制逼近，0.5m 判达 |
| `ORBIT` | 绕点飞行 | 切向速度 + 径向修正 |
| `YAW_TO` | 绝对航向 | 航向 P 控制 |
| `RTL` / `EMERGENCY_STOP` | 返航 / 急停 | **直连** `/fmu/in/vehicle_command` |
| `SET_SPEED` | 默认速度 | 更新 bridge 内 `default_speed_xy/z` |
| `SEARCH` | 原地观察 | 返回 SEARCH_RESULT，允许空结果 |
| `FIND_AND_GOTO` | 视觉搜索并前往 | 见 §6 |

**多步任务**：`{"plan":[{"action":...}, ...]}` 由 `llm_client._execute_plan` 串行执行，每步等待 TELEMETRY 中 command 回到 `IDLE`/`HOVER`（`GOTO_NED`+规划器模式最长 90s）。

---

## 6. L4/L5 详解：JSON → 连续 setpoint → PX4

### 6.1 text_command_bridge（Planner / Executor 分离）

- **角色**：Planner/Translator；**不**直接向 PX4 发原始 MAVLink（除 RTL/EMERGENCY_STOP）。
- **订阅**：`/uav/user_command`、`/fmu/out/vehicle_local_position`、`/fmu/out/vehicle_status`、可选 `/uav/semantic_targets_world`。
- **发布**：
  - `/hw_insight/keyboard_velocity`（`HWSimpleKeyboardInfo`：vx, vy, vz, yaw）
  - `/uav/llm_task_status`（状态机事件 + 5Hz TELEMETRY）
  - 可选 `/uav/target_goal`（EGO-Planner）
  - `FIND_AND_GOTO` 时 `/uav/target_query`
- **控制循环**：`create_timer(0.1)` → **10 Hz**，与 Offboard 心跳一致；内嵌 TAKEOFF/GOTO/ORBIT/YAW 比例控制。

状态流转示例：`RECEIVED` → `MAPPED` → `PUBLISHED` → 持续 `TELEMETRY`。

### 6.2 move_velocity（Executor + 安全闸门）

- **订阅**：`/hw_insight/keyboard_velocity`
- **发布**：`/fmu/in/offboard_control_mode`、`/fmu/in/trajectory_setpoint`（10 Hz timer）
- **`flight_enabled` 闸门**：启动后**不向 PX4 发任何信号**，直到收到 `z < -5 m/s`（TAKEOFF ARM 相）；防止 launch 即解锁。
- **Offboard 流程**：DISARMED + 起飞速度 → `DO_SET_MODE` Offboard + ARM → 持续 `TrajectorySetpoint.velocity`。

### 6.3 与 PX4 的通信栈

```text
ROS 2 (hw_insight)
    ↔ Micro-XRCE-DDS Agent (udp4 :8888)
    ↔ PX4 SITL (none_iris)
    ↔ AirSim (TCP 4560, Windows UE)
```

主链使用 **`px4_msgs` + uXRCE-DDS**，非 MAVROS 主链。

---

## 7. 视觉扩展链路（FIND_AND_GOTO，可选）

须**额外**启动 `semantic_perception.launch.py`（主 launch **不**内置 YOLO）。

```mermaid
sequenceDiagram
    participant LC as llm_client
    participant TCB as text_command_bridge
    participant YOLO as yolo_world_detector
    participant PIPE as grounding+TF
    participant PX4 as 飞行

    LC->>TCB: FIND_AND_GOTO {query}
    TCB->>YOLO: /uav/target_query (on_query 单帧)
    YOLO->>PIPE: detections_2d → camera/world 目标
    PIPE->>TCB: /uav/semantic_targets_world
    TCB->>TCB: 最高置信度 → ENU→NED
    TCB->>PX4: 内部 GOTO_NED
```

要点：

- **编排**：「LLM 先定找什么，再触发 YOLO」；非先全图检测再喂 LLM。
- **超时**：默认 20s 无目标 → `SEARCH_FAILED` → HOVER。
- **坐标**：`semantic_target_tf_node` 输出 ENU；bridge 转为 NED `x=North, y=East`，高度保持当前机高。
- **规划器模式**：`planner_mode_for_goto=true` 时 GOTO 可发 `/uav/target_goal`，由 `planner_velocity_bridge` ENU→NED 速度接管。

---

## 8. 关键 ROS Topic 数据流表

| Topic | 类型 | 发布者 | 订阅者 | 载荷含义 |
|-------|------|--------|--------|----------|
| `/uav/nl_input` | String | 外部/WebUI | llm_client | 远程自然语言入口 |
| `/uav/user_command` | String JSON | llm_client、测试脚本 | text_command_bridge | **动作协议总线** |
| `/uav/llm_task_status` | String JSON | text_command_bridge | llm_client、TUI、WebUI | 事件 + TELEMETRY |
| `/hw_insight/keyboard_velocity` | HWSimpleKeyboardInfo | text_command_bridge、planner_bridge | move_velocity | NED 速度 setpoint |
| `/fmu/out/vehicle_local_position` | px4_msgs | PX4 | text_command_bridge | NED 位置/速度/航向 |
| `/fmu/in/trajectory_setpoint` | px4_msgs | move_velocity | PX4 | Offboard 速度指令 |
| `/uav/llm_raw_plan` | String | llm_client | WebUI | 原始 LLM 输出 |
| `/uav/guardrail_log` | String | llm_client | WebUI | 守卫拦截原因 |
| `/uav/validated_plan` | String | llm_client | WebUI | 校验后命令 |
| `/uav/target_query` | String | text_command_bridge | yolo_world_detector | 检测 prompt |
| `/uav/semantic_targets_world` | String JSON | semantic_target_tf_node | text_command_bridge | 世界系目标列表 |

---

## 9. 标准运行拓扑（汇报用简图）

```text
[Windows] AirSim UE
[WSL]   PX4 SITL ── XRCE Agent :8888
[WSL]   ros2 launch hw_insight text_command_test.launch.py
          ├─ airsim_node
          ├─ move_velocity          ← 执行层
          └─ text_command_bridge    ← 翻译/规划层
[WSL]   ros2 run hw_insight llm_client   ← 决策层（独立终端，避免 launch 吞 stdin）
[可选]  ros2 launch hw_insight semantic_perception.launch.py
[可选]  ros2 launch hw_insight uav_sim.launch.py enable_ego_planner:=true
```

---

## 10. 论文口径：可汇报的贡献边界

### 10.1 建议强调（RQ1/RQ2）

1. **ROS 2 Agent 框架**：自然语言 → JSON 任务原语 → PX4/AirSim 可执行行为的分层解耦。
2. **Intent + Compiler 双阶段**：降低小模型飞控幻觉；确定性编译保证 NED/机体语义一致。
3. **鲁棒提取**：三层 JSON 恢复 + action 别名库 + 相对运动语言兜底。
4. **独立安全层**：`consistency_guard`、`safety_validator`、离线门、`flight_enabled` 闸门。
5. **闭环遥测**：TELEMETRY 回填 Prompt，支持多步 plan 与任务完成判定。

### 10.2 建议弱化（一笔带过）

- YOLO-World、深度逆投影、EGO-Planner：系统支撑，非核心算法贡献。
- Micro-XRCE-DDS：通信背景，非方法创新。
- VINS-Fusion、真机实验：当前路线外。

### 10.3 核心实验指标（与代码一致）

| 指标 | 定义 |
|------|------|
| JSON 指令生成成功率 | LLM 输出经 `_extract_json_robust` 可解析且 action/intent 合法的比例 |
| 任务原语识别准确率 | 最终发布的 action 与用户意图一致（可人工标注） |
| 任务完成率 | TELEMETRY 显示目标 command 正常结束（如 GOTO 判达、LAND 后 DISARM） |

---

## 11. 示例：一句「向前飞 10 米」的完整变换

| 步骤 | 数据 |
|------|------|
| 用户输入 | `向前飞 10 米` |
| 规则快路径命中 | `MOVE_REL {dx:10, dy:0, dz:0, duration:5}`（无需 LLM） |
| user_command | `{"action":"MOVE_REL","params":{"dx":10,"dy":0,"dz":0,"duration":5}}` |
| bridge 映射 | `vx=2, vy=0, vz=0` 持续 5s（机体前向旋转到 NED） |
| move_velocity | `TrajectorySetpoint.velocity = [vx_ned, vy_ned, vz]` |
| PX4 | Offboard 速度跟踪 → AirSim 机体位移 |

若用户在地面且未起飞：`llm_client` 可先自动插入 `TAKEOFF`，再执行 `MOVE_REL`。

---

## 12. 源码索引（快速定位）

| 能力 | 路径 |
|------|------|
| LLM 节点主入口 | `hw_insight/llm_client.py` |
| Intent Prompt | `hw_insight/llm_intent_parser.py` |
| Intent → Action | `hw_insight/command_compiler.py` |
| Intent 归一化 | `hw_insight/intent_schema.py` |
| 语义一致性守卫 | `hw_insight/consistency_guard.py` |
| 参数安全限幅 | `hw_insight/safety_validator.py` |
| 命令桥接与 10Hz 控制 | `hw_insight/text_command_bridge.py` |
| PX4 Offboard 执行 | `hw_insight/move_velocity.py` |
| 动作协议规范 | `COMMAND_PROTOCOL.md` |
| 主 launch | `launch/text_command_test.launch.py` |

---

## 13. 修订记录

| 日期 | 说明 |
|------|------|
| 2026-06-03 | 初版：基于当前 `parser_mode=intent` 默认链路与 COMMAND_PROTOCOL v2.2 |
