> 历史设计稿。已合入的功能、连接方式和限制以 [WebUI 使用说明](../../../../webui/README.md) 为准。

# WebUI 系统集成工程计划

> 文档版本：v1.0 · 创建日期：2026-05-26
> 目标：将 `/home/hw/aeromind-webui` 前端与 `hw_insight` ROS 2 系统形成真实闭环，每个阶段有明确验收标准和 Review 门控。

---

## 当前缺口全景（基线审计）

| 编号 | 缺口类型 | 前端期望 | 后端实际 | 影响范围 |
|---|---|---|---|---|
| G1 | topic 名称不匹配 | `/uav/detections` | `/uav/detections_2d` | YOLO 检测框叠层 |
| G2 | topic 名称不匹配 | `/uav/yolo_prompt` | `/uav/target_query` | Update Prompt 按钮 |
| G3 | topic 名称不匹配 | `/uav/camera/rgb/image_raw` | `/airsim_node/PX4/CameraDepth1/Scene` | 视频流黑屏 |
| G4 | 数据字段不匹配 | `bbox: [x1,y1,x2,y2]` 数组 | `bbox: {x_min,y_min,x_max,y_max}` 对象 | 检测框位置错误 |
| G5 | 后端未发布 | `/uav/llm_raw_plan` | 无人发布 | RAW PLAN Tab 空白 |
| G6 | 安全指令断链 | E-STOP → 实际飞控停止 | 仅更新状态机显示 | 安全功能不完整 |
| G7 | 控制指令断链 | HOLD → 无人机悬停 | 仅更新状态机显示 | 飞行控制无效 |
| G8 | 状态机不完整 | SEARCHING / FINDING 状态 | 未映射 SEARCH_FOUND 等 | 视觉任务状态不可观测 |
| G9 | 深度图黑屏 | `/uav/camera/depth/image_raw` | `/airsim_node/PX4/CameraDepth1/DepthPlanar` | 深度图视图无内容 |

---

## 集成路线图

```
Phase 1 → Phase 2 → Phase 3 → Phase 4 → Phase 5
  ↓          ↓          ↓          ↓          ↓
Topic对齐   决策链     安全控制   状态机     全链路
快速修复    透明化     接入执行   完善       端到端测试
(G1-G4)   (G5)      (G6-G7)   (G8)      Review
```

**原则**：每个 Phase 完成后必须通过 Review Gate 才能进入下一阶段；修改后端时零侵入已有核心逻辑。

---

## Phase 1：Topic 对齐与数据格式修复

**目标**：视频流、YOLO 叠层、Prompt 修改三个感知功能全部真实可用。
**涉及缺口**：G1、G2、G3、G4、G9
**修改范围**：前端 `topicNames.ts` + `BboxOverlay.tsx`；后端 `webui_bridge.launch.py`

### 任务清单

- [ ] **P1-T1**：修改前端 `topicNames.ts`，对齐 3 个 topic 名称
  - `/uav/detections` → `/uav/detections_2d`
  - `/uav/yolo_prompt` → `/uav/target_query`
  - 视频流 RGB → `/airsim_node/PX4/CameraDepth1/Scene`
  - 视频流 Depth → `/airsim_node/PX4/CameraDepth1/DepthPlanar`

- [ ] **P1-T2**：修改前端 `BboxOverlay.tsx`，适配 bbox 字段格式
  - YOLO 实际输出：`{x_min, y_min, x_max, y_max}`
  - 前端当前期望：`[x1, y1, x2, y2]` 数组

- [ ] **P1-T3**：修改前端 `PerceptionFeed.tsx`，适配 YOLO detections JSON 的实际字段
  - 实际字段：`label`、`score`（非 `confidence`）、`bbox`（对象）

- [ ] **P1-T4**：在 `webui_bridge.launch.py` 中确认 `web_video_server` 配置无误

### Review Gate R1

| 验收项 | 通过条件 |
|---|---|
| 视频流 RGB | 浏览器感知面板显示 AirSim 实时画面，帧率 ≥ 10fps |
| YOLO 检测框 | 有目标时检测框正确叠加在画面对应位置 |
| Update Prompt | 修改 prompt 后 `yolo_world_detector` 日志显示新类别生效 |
| 深度图切换 | 点击 Depth Map 视图有深度图画面 |

---

## Phase 2：决策链透明化（RAW PLAN 填充）

**目标**：Decision Logs 三个 Tab 均有真实数据，LLM 推理过程对用户完全可见。
**涉及缺口**：G5
**修改范围**：`llm_client.py`（最小侵入），`webui_state_bridge.py`

### 任务清单

- [ ] **P2-T1**：在 `llm_client.py` 的推理流水线中，于 LLM 返回 raw 响应后立即发布到 `/uav/llm_raw_plan`
  - 修改点：`_process_nl()` 和 `_process_nl_intent()` 中 `raw = self._call_llm(...)` 之后
  - 内容：原始 LLM 字符串（含 `<think>` 标签，方便调试）

- [ ] **P2-T2**：`llm_client.py` 在安全校验通过、命令即将发出前，发布到 `/uav/validated_plan`
  - 修改点：`_publish_cmd()` 之前
  - 内容：完整的 `{action, params, ...}` JSON

- [ ] **P2-T3**：`llm_client.py` 在安全守卫拦截时，发布到 `/uav/guardrail_log`
  - 修改点：安全拦截分支（`not _system_online()`、参数越界等）

- [ ] **P2-T4**：`webui_state_bridge.py` 移除对 `/uav/llm_raw_plan_internal` 的依赖（清理死代码）

### Review Gate R2

| 验收项 | 通过条件 |
|---|---|
| RAW PLAN Tab | 输入一条自然语言指令后，Tab 内显示 LLM 原始返回内容（含 think block） |
| VALIDATED PLAN Tab | 命令发出后，Tab 显示实际下发的 action + params JSON |
| GUARDRAIL LOGS Tab | 输入非法指令（如 "fly to unknown"），Tab 出现拦截记录 |
| Actions Blocked 计数 | 每次拦截后右上角计数 +1 |

---

## Phase 3：安全控制接入执行层

**目标**：WebUI 的安全按钮真实生效，E-STOP / HOLD 能改变飞机状态。
**涉及缺口**：G6、G7
**修改范围**：`text_command_bridge.py`（新增订阅），前端 `FlightControl.tsx`

### 任务清单

- [ ] **P3-T1**：`text_command_bridge.py` 新增订阅 `/uav/emergency_stop`（`std_msgs/Bool`）
  - 收到 `True` 时，直接调用现有 `_execute_emergency_stop()` 逻辑
  - 优先级：高于一切普通任务，不经过 LLM 解析

- [ ] **P3-T2**：`text_command_bridge.py` 新增订阅 `/uav/mode_override`（`std_msgs/String`）
  - `"HOLD"` → 等价于发 `{"action": "HOVER", "params": {}}`
  - `"OFFBOARD"` → 确保处于 Offboard 模式（move_velocity 心跳已在维持，发送 HOVER 即可）

- [ ] **P3-T3**：前端 `FlightControl.tsx` E-STOP 二次确认逻辑审查
  - 确认二次确认超时为 3s，期间可取消
  - 确认发送的是 `std_msgs/Bool` 而非 String

### Review Gate R3

| 验收项 | 通过条件 |
|---|---|
| E-STOP 生效 | 无人机飞行中点击 E-STOP 并确认，无人机 ≤500ms 内触发 EMERGENCY_STOP |
| HOLD 生效 | 点击 HOLD，无人机切换到悬停状态，`/uav/llm_task_status` 出现 `HOVER` |
| 安全优先级 | LLM 正在处理指令期间触发 E-STOP，E-STOP 优先执行 |

---

## Phase 4：状态机完善（视觉任务可观测）

**目标**：`FIND_AND_GOTO` 完整任务流程在 WebUI 状态机上可视化。
**涉及缺口**：G8
**修改范围**：`webui_state_bridge.py`（增加状态映射），前端 `StateMachineFlow.tsx`

### 任务清单

- [ ] **P4-T1**：`webui_state_bridge.py` 补充 `llm_task_status` 状态映射
  - `SEARCHING` → `FINDING`
  - `SEARCH_FOUND` → `GOING`
  - `SEARCH_FAILED` → `HOVER`
  - `GOTO_NED_ARRIVED` → `COMPLETED`

- [ ] **P4-T2**：前端 `StateMachineFlow.tsx` 在主流程中补充 `FINDING` 节点
  - 当前：`IDLE → PARSING → GOING → AVOIDANCE → COMPLETED`
  - 新增：`IDLE → PARSING → FINDING → GOING → COMPLETED`（FINDING 与 GOING 可并排）

- [ ] **P4-T3**：前端 `StateMachineFlow.tsx` 对 FAILSAFE 状态增加视觉告警
  - FAILSAFE 时整个状态机区域边框变红 + 闪烁

### Review Gate R4

| 验收项 | 通过条件 |
|---|---|
| FINDING 可见 | 发送 `FIND_AND_GOTO` 指令后，状态机节点高亮从 PARSING → FINDING |
| SEARCH_FOUND 跳转 | YOLO 找到目标后，节点自动跳转到 GOING |
| SEARCH_FAILED 回落 | 20s 超时后，节点跳到 HOVER |
| FAILSAFE 告警 | 触发 E-STOP 后状态机区域变红 |

---

## Phase 5：全链路端到端集成测试

**目标**：以论文核心实验流程为测试用例，完整跑通 WebUI 作为唯一操控界面的端到端链路。
**不涉及代码修改，纯验证**

### 测试用例

| TC | 操作 | 期望结果 |
|---|---|---|
| TC-01 | WebUI 输入"起飞到 6 米" | RAW PLAN 显示 LLM 输出、VALIDATED PLAN 显示 TAKEOFF JSON、无人机起飞、状态机 GOING |
| TC-02 | WebUI 输入"向前飞 10 米" | 无人机前进、遥测位置变化、状态机 GOING → COMPLETED |
| TC-03 | WebUI 修改 YOLO Prompt 为 "person" 后输入"找到前方的人并飞过去" | FINDING 状态出现、检测框叠层显示人物、无人机飞向目标 |
| TC-04 | 无人机飞行中点击 E-STOP | ≤500ms 内无人机悬停/RTL、FAILSAFE 状态机告警 |
| TC-05 | WebUI 输入非法指令"飞到100米高度" | GUARDRAIL LOGS 出现拦截记录、无人机不动 |
| TC-06 | 关闭 rosbridge（模拟断网）再恢复 | 前端状态灯变红 → 自动重连 → 状态灯变绿 |

### Review Gate R5（最终 Release 门控）

| 维度 | 指标 | 通过阈值 |
|---|---|---|
| 功能完整性 | TC-01 ~ TC-06 全部通过 | 6/6 |
| 响应延迟 | 输入指令到 RAW PLAN 显示 | ≤ LLM 推理时间 + 200ms |
| 视频流稳定性 | 连续运行 10min 不断流 | 无中断 |
| 安全可靠性 | TC-04 连续测试 5 次 | 5/5 成功 |

---

## 执行时间线

| Phase | 估计工时 | 依赖 |
|---|---|---|
| Phase 1 | 1-2h（纯前端改动） | 无 |
| Phase 2 | 2-3h（最小侵入 llm_client） | Phase 1 |
| Phase 3 | 1-2h（text_command_bridge 新增订阅） | Phase 2 |
| Phase 4 | 1h（桥接+前端状态节点） | Phase 3 |
| Phase 5 | 2-3h（联调测试） | Phase 4 |
| **合计** | **约 7-11h** | |

---

## 变更影响评估

| 文件 | 修改性质 | 风险 |
|---|---|---|
| `topicNames.ts` | 字符串常量替换 | 零风险 |
| `BboxOverlay.tsx` | 字段解析适配 | 低风险 |
| `PerceptionFeed.tsx` | 字段名称映射 | 低风险 |
| `llm_client.py` | 新增 publish 调用（不改现有逻辑） | 低风险 |
| `text_command_bridge.py` | 新增订阅 + callback（复用现有 execute 函数） | 低风险 |
| `webui_state_bridge.py` | 新增状态映射条目 | 零风险 |
| `StateMachineFlow.tsx` | 新增 UI 节点 | 零风险 |
