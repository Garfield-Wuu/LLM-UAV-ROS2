> 历史设计稿。已合入的功能、连接方式和限制以 [WebUI 使用说明](../../../../webui/README.md) 为准。

# AeroMind WebUI 工程规划文档

> 文档版本：v1.0
> 创建日期：2026-05-21
> 定位：基于产品经理视角的 Web 端前端上位机系统工程规划，面向「AeroMind LLM 无人机具身智能自主控制平台」

---

## 目录

1. [项目背景与目标](#1-项目背景与目标)
2. [技术选型决策](#2-技术选型决策)
3. [系统整体架构](#3-系统整体架构)
4. [前端目录结构](#4-前端目录结构)
5. [UI 模块功能拆解与组件设计](#5-ui-模块功能拆解与组件设计)
6. [后端桥接层设计（ROS 2 ↔ Web）](#6-后端桥接层设计ros-2--web)
7. [API 接口规范](#7-api-接口规范)
8. [数据流总览](#8-数据流总览)
9. [开发阶段规划（里程碑）](#9-开发阶段规划里程碑)
10. [验收标准与质量门控](#10-验收标准与质量门控)
11. [已知风险与规避策略](#11-已知风险与规避策略)

---

## 1. 项目背景与目标

### 1.1 为什么要做 WebUI 上位机

当前 AeroMind 系统的人机交互入口是终端命令行（ROS 2 topic publish / rqt），存在以下问题：

| 问题 | 影响 |
|---|---|
| 无可视化决策链 | LLM 原始输出与安全过滤后结果不可观测，调试困难 |
| 无实时感知视图 | 无法在同一界面看到 YOLO 检测叠层与飞行状态的关联 |
| 紧急干预入口深 | E-STOP / RTL 需要手动发 topic，存在安全隐患 |
| 实验数据无法留存 | 实验指标（JSON 成功率等）缺乏可视化记录 |

### 1.2 核心目标

1. **决策透明化**：将「自然语言 → LLM 原始 JSON → 安全校验 → 飞控执行」的完整链路可视化。
2. **安全接管唯一入口**：E-STOP / RTL / HOLD 按钮具有最高优先级，且物理上独立于其他交互区域。
3. **零代码感知调参**：允许在前端实时修改 YOLO-World 检索词，无需重启节点。
4. **工程验证支撑**：系统健康看板支持论文实验排障（区分算力瓶颈 vs. 通信瓶颈 vs. LLM 响应延迟）。

### 1.3 产品对齐

本 WebUI 对应论文第五章「系统实现与仿真验证」中的「上位机交互与可视化模块」，属于**系统支撑层实现**，不作为核心算法贡献，但为 RQ1 的「可靠转换机制」和 RQ2 的「模型对比实验」提供唯一可信的数据观察入口。

---

## 2. 技术选型决策

### 2.1 前端框架

| 选项 | 优势 | 劣势 | 结论 |
|---|---|---|---|
| React + TypeScript + Vite | 生态最成熟、组件化强、类型安全 | 学习成本略高 | ✅ **选用** |
| Vue 3 + Vite | 上手快 | 大型状态管理稍弱 | 备选 |
| 纯 HTML/JS | 无构建依赖 | 不可维护 | ❌ |

**选定：React 18 + TypeScript 5 + Vite 5**

### 2.2 UI 组件库 & 样式

| 选项 | 结论 | 原因 |
|---|---|---|
| Tailwind CSS v3 | ✅ **主样式引擎** | 暗色驾驶舱风格的原子化控制，无需对抗组件库默认样式 |
| shadcn/ui | ✅ **基础组件** | 无样式绑定，可完全受 Tailwind 控制，提供 Button/Badge/Tabs/Card |
| Recharts | ✅ **遥测图表** | React 原生，轻量，支持实时刷新 |
| Leaflet + react-leaflet | ✅ **任务地图** | 离线瓦片支持好，适合实验室环境 |

### 2.3 实时通信

| 通道 | 用途 | 方案 |
|---|---|---|
| 遥测/状态订阅 | 高频单向推送（~10Hz） | **rosbridge_suite WebSocket** (`ws://host:9090`) |
| 指令下发 | 低频双向 RPC | rosbridge `publish` / `call_service` |
| 视频流 | 机载 RGB 图像 | **MJPEG-over-HTTP**（`/uav/camera/rgb/compressed` → `/video_feed`） |
| 深度图流 | 切换视图 | 同上，独立端点 |

> **为什么选 rosbridge 而非自定义 FastAPI？**
> `rosbridge_suite` 是 ROS 2 官方支持的 WebSocket JSON 桥，与 `rclpy` 零额外耦合，可直接订阅/发布任意已有 topic，无需为每个数据字段写适配器。自定义 FastAPI 桥仅在需要复杂业务逻辑（如鉴权、限流）时引入。

### 2.4 后端桥接服务

```
rosbridge_server   → port 9090  (WebSocket, JSON ROS 2 protocol)
web_video_server   → port 8080  (MJPEG HTTP stream)
```

两者均为标准 ROS 2 包，通过 launch 文件统一启动。

### 2.5 构建与部署

- **开发环境**：`vite dev` + proxy 转发到 `localhost:9090`
- **生产部署**：`vite build` → 静态文件由 `nginx` 或 Python `http.server` 托管，与 ROS 2 同机运行

---

## 3. 系统整体架构

```
┌─────────────────────────────────────────────────────────────────┐
│                        浏览器 / WebUI                           │
│  React + TypeScript + Tailwind CSS + shadcn/ui                 │
│                                                                 │
│  ┌──────────────┐ ┌──────────────┐ ┌──────────────────────┐   │
│  │ LLM Command  │ │ Perception   │ │ Telemetry / Map /    │   │
│  │ Center       │ │ Feed + YOLO  │ │ System Health        │   │
│  └──────┬───────┘ └──────┬───────┘ └──────────┬───────────┘   │
│         │                │                    │               │
│  ┌──────▼────────────────▼────────────────────▼───────────┐   │
│  │              useRosBridge  /  useWebSocket Hook        │   │
│  │              (roslibjs / native WebSocket)             │   │
│  └──────────────────────────────┬─────────────────────────┘   │
└─────────────────────────────────┼───────────────────────────────┘
                                  │ ws://host:9090
                                  │ http://host:8080/video_feed
┌─────────────────────────────────┼───────────────────────────────┐
│                    ROS 2 桥接层  │                               │
│                                 ▼                               │
│  ┌─────────────────────────────────────────────────────────┐   │
│  │  rosbridge_server (WebSocket JSON Bridge, port 9090)    │   │
│  │  web_video_server (MJPEG HTTP, port 8080)               │   │
│  └─────────┬──────────────────────────────────────────────┘   │
│             │                                                   │
│  ┌──────────▼──────────────────────────────────────────────┐   │
│  │              ROS 2 Topic / Service 层                   │   │
│  │                                                         │   │
│  │  /uav/user_command    (std_msgs/String)  ← 指令输入     │   │
│  │  /uav/llm_raw_plan    (std_msgs/String)  → LLM 原始     │   │
│  │  /uav/validated_plan  (std_msgs/String)  → 校验后计划   │   │
│  │  /uav/guardrail_log   (std_msgs/String)  → 安全日志     │   │
│  │  /uav/state_machine   (std_msgs/String)  → 状态机       │   │
│  │  /fmu/out/vehicle_..  (px4_msgs/*)       → 遥测数据     │   │
│  │  /uav/camera/rgb/..   (sensor_msgs/Img)  → 视频流       │   │
│  │  /uav/yolo_prompt     (std_msgs/String)  ← YOLO Prompt  │   │
│  │  /uav/detections      (std_msgs/String)  → 检测结果     │   │
│  │  /uav/system_health   (std_msgs/String)  → 健康状态     │   │
│  │  /uav/emergency_stop  (std_msgs/Bool)    ← E-STOP       │   │
│  └─────────────────────────────────────────────────────────┘   │
│                                                                 │
│  ┌──────────────────────────────────────────────────────────┐   │
│  │  hw_insight ROS 2 节点群                                 │   │
│  │  llm_client · safety_validator · mission_manager         │   │
│  │  commander_node · yolo_world_detector · text_cmd_bridge  │   │
│  └──────────────────────────────────────────────────────────┘   │
└─────────────────────────────────────────────────────────────────┘
```

---

## 4. 前端目录结构

```
aeromind-webui/
├── public/
│   └── favicon.ico
├── src/
│   ├── main.tsx                    # 入口
│   ├── App.tsx                     # 根布局（三列 Grid）
│   │
│   ├── hooks/                      # 自定义 Hooks（数据层）
│   │   ├── useRosBridge.ts         # roslib.js WebSocket 连接管理
│   │   ├── useTelemetry.ts         # 订阅遥测 topic，返回飞行状态
│   │   ├── useStateMachine.ts      # 订阅任务状态机
│   │   ├── useDecisionLogs.ts      # 订阅三条决策日志 topic
│   │   ├── useSystemHealth.ts      # 订阅系统健康状态
│   │   └── useVideoStream.ts       # 管理 MJPEG 视频流 URL
│   │
│   ├── components/
│   │   ├── layout/
│   │   │   ├── TopBar.tsx           # 顶部状态栏（PX4/ROS/LLM/VINS 状态灯）
│   │   │   └── ThreeColumnLayout.tsx
│   │   │
│   │   ├── llm/
│   │   │   ├── CommandCenter.tsx    # 模块1: 对话界面
│   │   │   ├── ChatMessage.tsx      # 单条消息气泡
│   │   │   └── CommandInput.tsx     # 输入框（自然语言/JSON 切换）
│   │   │
│   │   ├── decision/
│   │   │   ├── DecisionPanel.tsx    # 模块2: 决策日志面板（Tabs）
│   │   │   ├── JsonViewer.tsx       # JSON 代码高亮渲染
│   │   │   └── GuardrailLog.tsx     # 安全拦截日志列表
│   │   │
│   │   ├── perception/
│   │   │   ├── PerceptionFeed.tsx   # 模块3: 感知视图容器
│   │   │   ├── VideoStream.tsx      # MJPEG 视频 + YOLO 叠层
│   │   │   ├── YoloPromptInput.tsx  # 动态 Prompt 修改输入
│   │   │   ├── BboxOverlay.tsx      # 检测框 SVG 叠层
│   │   │   └── ViewSwitcher.tsx     # RGB / Depth / EGO 切换
│   │   │
│   │   ├── control/
│   │   │   ├── FlightControl.tsx    # 模块4: 飞行模式与紧急干预
│   │   │   ├── EStopButton.tsx      # 大红按钮组件
│   │   │   └── ModeButton.tsx       # HOLD / OFFBOARD / TRIM 按钮
│   │   │
│   │   ├── statemachine/
│   │   │   └── StateMachineFlow.tsx # 模块5: 状态流程图
│   │   │
│   │   ├── telemetry/
│   │   │   ├── TelemetryPanel.tsx   # 模块6: 遥测数据面板
│   │   │   └── TelemetryRow.tsx     # 单行遥测数据
│   │   │
│   │   ├── map/
│   │   │   ├── MissionMap.tsx       # 模块7: 任务地图
│   │   │   ├── DroneMarker.tsx      # 无人机位置 Marker
│   │   │   └── TrajectoryLayer.tsx  # 已飞/规划轨迹图层
│   │   │
│   │   └── health/
│   │       ├── SystemHealth.tsx     # 模块8: 系统健康看板
│   │       ├── HealthBar.tsx        # 百分比进度条
│   │       └── StatusBadge.tsx      # 绿/黄/红状态灯
│   │
│   ├── store/                       # Zustand 全局状态
│   │   ├── connectionStore.ts       # ROS 桥接连接状态
│   │   ├── telemetryStore.ts        # 最新遥测快照
│   │   ├── missionStore.ts          # 任务历史 & 当前计划
│   │   └── healthStore.ts           # 系统健康快照
│   │
│   ├── lib/
│   │   ├── rosbridge.ts             # roslibjs 封装（发布/订阅/服务）
│   │   ├── topicNames.ts            # 所有 topic 名称常量
│   │   └── utils.ts                 # 通用工具函数
│   │
│   └── types/
│       ├── telemetry.ts             # 遥测数据类型定义
│       ├── mission.ts               # 任务/计划类型定义
│       └── health.ts                # 健康状态类型定义
│
├── package.json
├── tsconfig.json
├── vite.config.ts
├── tailwind.config.ts
└── README.md
```

---

## 5. UI 模块功能拆解与组件设计

### 模块 0：顶部状态栏（TopBar）

**功能**：全局连接状态一览，对标效果图顶部的五个状态灯。

| 字段 | 数据来源 | 更新频率 |
|---|---|---|
| PX4 Status | `/fmu/out/vehicle_status` | 5 Hz |
| ROS 2 Status | rosbridge 连接状态 | 实时 |
| LLM Status | `/uav/system_health` JSON 字段 | 2 Hz |
| VINS Status | `/uav/system_health` JSON 字段 | 2 Hz |
| 当前时间 | 浏览器本地时间 | 1 Hz |

**状态颜色规则**：
- 绿色（Connected / Online）：正常
- 黄色（Degraded / Slow）：响应超时 > 2s
- 红色（Disconnected / Error）：5s 无心跳

---

### 模块 1：LLM COMMAND CENTER（对话中心）

**功能**：自然语言输入 + LLM 意图回显。

**组件交互流程**：
```
用户输入文字 → CommandInput.tsx
    │
    ▼
publish to /uav/user_command (std_msgs/String)
    │
    ▼ (ROS 2 内部处理: llm_client.py → intent 解析)
    │
    ▼
subscribe /uav/llm_raw_plan → ChatMessage 显示 LLM 回复
```

**UI 细节**：
- 消息气泡：用户消息右对齐蓝色，LLM 回复左对齐深灰色。
- 输入框底部有「自然语言 / JSON」切换 Toggle：JSON 模式下直接 bypass LLM，将 JSON 内容发给安全校验层。
- 历史消息可滚动，保留最近 50 条。
- 发送快捷键：`Enter`（换行：`Shift+Enter`）。

**关键 Hook**：`useDecisionLogs.ts` 订阅 `/uav/llm_raw_plan`

---

### 模块 2：DECISION LOGS & SAFETY（决策日志）

**功能**：三标签页展示决策链透明化数据。

**标签页定义**：

| Tab | 订阅 Topic | 展示内容 |
|---|---|---|
| RAW PLAN | `/uav/llm_raw_plan` | LLM 原始输出（含非法/截断 JSON） |
| VALIDATED PLAN | `/uav/validated_plan` | 安全校验通过后的结构化 JSON |
| GUARDRAIL LOGS | `/uav/guardrail_log` | 被拦截的指令列表（时间戳 + 原因） |

**JSON 展示规范**：
- 使用 `JsonViewer.tsx` 渲染高亮，不同字段类型用不同颜色区分。
- VALIDATED PLAN 展示字段：`task_id`, `task_type`, `target_prompt`, `safe_bounds`, `max_speed` 等（与 `intent_schema.py` 对齐）。
- GUARDRAIL LOGS 每行格式：`[时间戳] ⚠ 被拦截原因 | 原始动作类型`

**右侧计数器**：「N Actions Blocked」实时显示本次会话累计被拦截次数（对应效果图中的「0 Actions Blocked」标牌）。

---

### 模块 3：PERCEPTION FEED & OBJECT DETECTION（感知视图）

**功能**：实时机载视频流 + YOLO 检测叠层 + 动态 Prompt 修改。

#### 3.1 视频流

- **来源**：`web_video_server` MJPEG 流（`http://host:8080/stream?topic=/uav/camera/rgb/image_raw`）
- **渲染**：`<img src={mjpegUrl} />` + CSS `object-fit: cover`
- **帧率目标**：≥15fps（取决于仿真分辨率，建议 640×480）

#### 3.2 YOLO 检测叠层

- **数据来源**：订阅 `/uav/detections`，格式为 JSON 字符串：
```json
{
  "frame_id": "camera_frame",
  "detections": [
    {"label": "Person", "confidence": 0.92, "bbox": [x1, y1, x2, y2]},
    {"label": "Red Object", "confidence": 0.85, "bbox": [x1, y1, x2, y2]}
  ]
}
```
- **渲染**：`BboxOverlay.tsx` 使用绝对定位 `<div>` 叠层覆盖在 `<img>` 之上，bbox 坐标按图像实际渲染尺寸归一化。
- **主目标特殊标注**：第一个匹配目标额外显示 3D 坐标（X/Y/Z NED），数据来源 `/uav/target_grounding`。

#### 3.3 YOLO Prompt 动态修改

```
YoloPromptInput 输入框
    │ 用户修改 prompt 文本（如 "person, red clothing"）
    ▼
点击「Update Prompt」按钮
    │
    ▼
publish to /uav/yolo_prompt (std_msgs/String)
    │
    ▼ yolo_world_detector.py 收到后动态更新检索类别
```

#### 3.4 视图切换

| 视图 | MJPEG 源 Topic |
|---|---|
| RGB Feed | `/uav/camera/rgb/image_raw` |
| Depth Map | `/uav/camera/depth/image_raw` |
| EGO-Planner | `/uav/ego_bspline_viz`（PointCloud2，转换为 canvas 渲染） |

---

### 模块 4：FLIGHT MODES & OVERRIDE（飞行模式与紧急干预）

**功能**：安全接管唯一物理入口。

**按钮规范**：

| 按钮 | 颜色 | 动作 | Topic/Service |
|---|---|---|---|
| E-STOP / RTL | 红色（醒目，更大尺寸） | 发布 True | `/uav/emergency_stop` (std_msgs/Bool) |
| HOLD | 橙色 | 切换悬停模式 | `/uav/mode_override` "HOLD" |
| OFFBOARD | 绿色 | 切换 Offboard 自主 | `/uav/mode_override` "OFFBOARD" |
| MANUAL TRIM | 灰色 | 进入微调模式 | `/uav/mode_override` "MANUAL_TRIM" |

**安全设计原则**：
- E-STOP 按钮周围有 8px 安全间距，防止误触。
- E-STOP 按钮触发后弹出确认对话框（二次确认，3 秒内可撤销）。
- 当前激活模式按钮高亮显示，与后端状态同步。

---

### 模块 5：STATE MACHINE（状态机流程图）

**功能**：可视化当前任务状态机阶段。

**状态节点**（与 `mission_manager.py` 状态定义对齐）：
```
IDLE → PARSING → FINDING → GOING → AVOIDANCE → COMPLETED
                               ↘ HOVER
                          ↘ LANDING
                     ↘ RTL
               ↘ FAILSAFE
```

**渲染方式**：CSS Flexbox 横向排列，当前状态节点高亮（绿色填充 + 发光效果），非当前节点灰色。

**数据来源**：订阅 `/uav/state_machine`（std_msgs/String），值为当前状态名称字符串。

---

### 模块 6：FLIGHT TELEMETRY（飞行遥测）

**功能**：关键飞行物理参数实时显示。

**数据字段**（来源：`/fmu/out/vehicle_local_position` + `/fmu/out/vehicle_attitude` + `/fmu/out/battery_status`）：

| 字段 | 单位 | 精度 | 更新率 |
|---|---|---|---|
| Altitude (Z-NED) | m | 0.1m | 10 Hz |
| Velocity (Vx,Vy,Vz) | m/s | 0.01 m/s | 10 Hz |
| Position (NED) | m | 0.1m | 10 Hz |
| Heading | ° | 1° | 10 Hz |
| Battery | % | 1% | 2 Hz |

**异常高亮规则**：
- 电量 < 20%：Battery 字段变红色闪烁。
- 高度 < 0.3m（接近地面）：Altitude 字段变黄色。
- Velocity > 5 m/s：速度字段变橙色。

---

### 模块 7：MISSION MAP & TRAJECTORY（任务地图）

**功能**：2D 俯视地图显示无人机位置与轨迹。

**地图底图**：
- 默认：OpenStreetMap 瓦片（本地缓存以支持离线实验）
- 可切换：卫星图（Esri/Mapbox，需网络）

**图层**：

| 图层 | 颜色 | 数据来源 |
|---|---|---|
| 无人机当前位置 Marker | 绿色飞机图标 | `/fmu/out/vehicle_local_position` 转换 GPS |
| 已飞轨迹（历史） | 灰色虚线 | 历史位置点队列（前端积累，最近 200 点） |
| LLM 规划目标点 | 红色 Pin | `/uav/validated_plan` JSON 中的 `target` 字段 |
| 规划路径（预期） | 绿色实线 | 从当前位置到目标点的直线（简化显示） |

**坐标转换注意事项**：
- PX4 使用 NED 坐标系（相对于起飞点）。
- Leaflet 使用 WGS84 经纬度。
- 需要前端实现 NED → WGS84 转换（基于起飞点 GPS 作为原点）。
- 起飞点 GPS 从 `/fmu/out/vehicle_gps_position` 获取并在起飞时锁定。

---

### 模块 8：SYSTEM HEALTH（系统健康看板）

**功能**：工程验证中的实时资源与链路监控。

**数据来源**：订阅 `/uav/system_health`，JSON 格式：
```json
{
  "ros2_core": {"status": "high", "latency_ms": 12},
  "micro_xrce": {"status": "high", "latency_ms": 8},
  "yolo_node": {"status": "high", "fps": 15.2},
  "vins_fusion": {"status": "medium", "fps": 8.1},
  "llm_backend": {"status": "medium", "last_response_ms": 1200},
  "gpu_load": 65,
  "cpu_load": 45
}
```

**显示规范**：
- 每项显示：名称 + 状态灯（green/yellow/red）+ 进度条（GPU/CPU 显示百分比）
- High → 绿色；Medium → 黄色；Low/Error → 红色
- GPU/CPU 负载条：0-100%，超 80% 变红色

**注意**：`system_health_publisher.py` 需要新增（见第 6 节），负责采集各节点状态并发布此 topic。

---

## 6. 后端桥接层设计（ROS 2 ↔ Web）

### 6.1 新增 ROS 2 节点：`system_health_publisher.py`

**职责**：聚合各节点健康状态并发布至 `/uav/system_health`。

**实现思路**：
- 监听各关键 topic 的最后接收时间戳，超时则标记为异常。
- 通过 `psutil` 采集 CPU/GPU 负载（GPU 通过 `nvidia-smi` 或 `pynvml`）。
- 以 2 Hz 发布 JSON 字符串到 `/uav/system_health`。

**需要监控的节点/话题**：
| 监控对象 | 健康判定条件 |
|---|---|
| ROS 2 Core | rosbridge 连接正常 |
| Micro-XRCE-DDS | `/fmu/out/vehicle_status` 在 500ms 内有更新 |
| YOLO Node | `/uav/detections` 在 2s 内有更新 |
| LLM Backend | Ollama API `/api/tags` 可响应 |
| VINS Fusion | 保留字段（当前不接入，返回 "offline"） |

### 6.2 新增 ROS 2 topic：`/uav/mode_override`

**类型**：`std_msgs/String`

**消费方**：修改 `text_command_bridge.py` 或新建 `mode_override_node.py`，将 `HOLD/OFFBOARD/MANUAL_TRIM` 映射为 PX4 飞行模式切换指令。

### 6.3 rosbridge 启动配置

在 `hw_insight` 的 launch 文件中添加：

```python
# launch/webui_bridge.launch.py
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='rosbridge_server',
            executable='rosbridge_websocket',
            name='rosbridge_websocket',
            parameters=[{
                'port': 9090,
                'address': '0.0.0.0',
            }]
        ),
        Node(
            package='web_video_server',
            executable='web_video_server',
            name='web_video_server',
            parameters=[{
                'port': 8080,
                'server_threads': 2,
            }]
        ),
    ])
```

---

## 7. API 接口规范

### 7.1 WebSocket 消息格式（rosbridge 协议）

**订阅 Topic（前端 → rosbridge）**：
```json
{
  "op": "subscribe",
  "topic": "/uav/validated_plan",
  "type": "std_msgs/String"
}
```

**收到消息（rosbridge → 前端）**：
```json
{
  "op": "publish",
  "topic": "/uav/validated_plan",
  "msg": {"data": "{\"task_id\": \"T001\", ...}"}
}
```

**发布指令（前端 → rosbridge）**：
```json
{
  "op": "publish",
  "topic": "/uav/user_command",
  "msg": {"data": "Find a red person and fly nearby"}
}
```

### 7.2 关键 Topic 清单

| Topic 名称 | 方向 | 类型 | 说明 |
|---|---|---|---|
| `/uav/user_command` | 前端→后端 | `std_msgs/String` | 用户自然语言或 JSON 指令 |
| `/uav/llm_raw_plan` | 后端→前端 | `std_msgs/String` | LLM 原始输出 |
| `/uav/validated_plan` | 后端→前端 | `std_msgs/String` | 安全校验后计划 |
| `/uav/guardrail_log` | 后端→前端 | `std_msgs/String` | 安全拦截日志 |
| `/uav/state_machine` | 后端→前端 | `std_msgs/String` | 当前状态机阶段名 |
| `/uav/system_health` | 后端→前端 | `std_msgs/String` | 系统健康 JSON |
| `/uav/detections` | 后端→前端 | `std_msgs/String` | YOLO 检测结果 JSON |
| `/uav/target_grounding` | 后端→前端 | `std_msgs/String` | 主目标 3D 坐标 |
| `/uav/yolo_prompt` | 前端→后端 | `std_msgs/String` | 动态 YOLO 检索词 |
| `/uav/emergency_stop` | 前端→后端 | `std_msgs/Bool` | E-STOP 触发信号 |
| `/uav/mode_override` | 前端→后端 | `std_msgs/String` | 飞行模式切换 |
| `/fmu/out/vehicle_local_position` | 后端→前端 | `px4_msgs/VehicleLocalPosition` | 位置遥测 |
| `/fmu/out/battery_status` | 后端→前端 | `px4_msgs/BatteryStatus` | 电量遥测 |

### 7.3 视频流 HTTP 接口

```
GET http://localhost:8080/stream?topic=/uav/camera/rgb/image_raw&quality=50
GET http://localhost:8080/stream?topic=/uav/camera/depth/image_raw&quality=50
```

---

## 8. 数据流总览

```
用户操作                前端组件               ROS 2 Topic                后端节点
─────────────────────────────────────────────────────────────────────────────────
输入自然语言  ──────→  CommandInput         /uav/user_command  ──────→  llm_client.py
                                                                              │
                                                                    llm_intent_parser.py
                                                                              │
LLM 回复显示  ←──────  ChatMessage       ←─ /uav/llm_raw_plan               │
                                                                    command_compiler.py
                                                                              │
                                                                    safety_validator.py
                                                                              │
校验计划显示  ←──────  DecisionPanel     ←─ /uav/validated_plan             │
                                                                     /uav/guardrail_log
                                                                              │
状态机更新   ←──────   StateMachine      ←─ /uav/state_machine   mission_manager.py
                                                                              │
                                                                    commander_node.py
                                                                              │
遥测刷新     ←──────   TelemetryPanel    ←─ /fmu/out/vehicle_*    PX4 / AirSim SITL
                                                                              │
YOLO 叠层    ←──────   BboxOverlay       ←─ /uav/detections      yolo_world_detector.py
                                                                              │
视频流       ←──────   VideoStream       ←─ web_video_server      AirSim Camera
                                                                              │
健康看板     ←──────   SystemHealth      ←─ /uav/system_health   system_health_publisher
```

---

## 9. 开发阶段规划（里程碑）

### Phase 0：基础设施搭建（预计 2 天）

**目标**：前端项目可运行，rosbridge 通信验证通过。

**任务清单**：
- [ ] 创建 `aeromind-webui` 前端项目（Vite + React + TypeScript + Tailwind）
- [ ] 安装依赖：`roslibjs`、`zustand`、`shadcn/ui`、`react-leaflet`、`recharts`
- [ ] 实现 `useRosBridge.ts`：rosbridge WebSocket 连接、断线重连、连接状态管理
- [ ] 实现 `TopBar.tsx`：静态布局 + rosbridge 连接状态灯
- [ ] 实现三列 Grid 布局骨架（空白占位组件）
- [ ] 安装并验证 `rosbridge_server` + `web_video_server` ROS 2 包
- [ ] 创建 `webui_bridge.launch.py` 启动文件
- [ ] **验收**：浏览器控制台能看到 rosbridge 握手成功日志

---

### Phase 1：核心数据链路（预计 3 天）

**目标**：决策链三个 Tab 能实时展示真实数据。

**任务清单**：
- [ ] 实现 `useDecisionLogs.ts`：同时订阅 3 条 topic
- [ ] 实现 `JsonViewer.tsx`：JSON 语法高亮（使用 `prism-react-renderer` 或纯 CSS）
- [ ] 实现 `DecisionPanel.tsx`：标签页切换 + JSON 显示 + Guardrail 日志列表
- [ ] 实现 `CommandInput.tsx`：文本框 + 发布到 `/uav/user_command` + 自然语言/JSON 切换
- [ ] 实现 `ChatMessage.tsx` + `CommandCenter.tsx`：对话气泡布局
- [ ] 实现 `useTelemetry.ts`：订阅 PX4 遥测 topic，处理 NED 单位换算
- [ ] 实现 `TelemetryPanel.tsx`：遥测数据显示 + 异常高亮
- [ ] **验收**：输入「起飞」指令，能在 RAW PLAN / VALIDATED PLAN Tab 中看到对应 JSON 更新

---

### Phase 2：感知视图（预计 2 天）

**目标**：视频流 + YOLO 叠层可用。

**任务清单**：
- [ ] 实现 `VideoStream.tsx`：MJPEG `<img>` 渲染 + 加载状态
- [ ] 实现 `BboxOverlay.tsx`：SVG/div 叠层，坐标归一化算法
- [ ] 实现 `YoloPromptInput.tsx`：修改 prompt 并发布至 `/uav/yolo_prompt`
- [ ] 实现 `ViewSwitcher.tsx`：RGB / Depth / EGO 三路切换
- [ ] 实现 `PerceptionFeed.tsx`：将上述组件组合，处理叠层定位
- [ ] **验收**：能看到实时视频画面 + YOLO 检测框正确叠加在目标物体上

---

### Phase 3：控制与状态机（预计 1.5 天）

**目标**：飞行控制按钮可用，状态机可视化。

**任务清单**：
- [ ] 实现 `EStopButton.tsx`：大红按钮 + 二次确认对话框 + 3s 撤销计时器
- [ ] 实现 `ModeButton.tsx`：模式切换按钮 + 后端状态同步高亮
- [ ] 实现 `FlightControl.tsx`：组合布局
- [ ] 实现 `useStateMachine.ts`：订阅 `/uav/state_machine`
- [ ] 实现 `StateMachineFlow.tsx`：横向节点流程图
- [ ] 后端：确认 `/uav/mode_override` topic 消费逻辑（修改 `text_command_bridge.py`）
- [ ] 后端：确认 `/uav/emergency_stop` topic 消费逻辑（最高优先级，在 `mission_manager.py` 中处理）
- [ ] **验收**：点击 HOLD 按钮，无人机悬停；E-STOP 触发 RTL；状态机节点正确高亮

---

### Phase 4：地图与系统健康（预计 2 天）

**目标**：任务地图轨迹可视化 + 健康看板运行。

**任务清单**：
- [ ] 实现 `DroneMarker.tsx` + `TrajectoryLayer.tsx`
- [ ] 实现 `MissionMap.tsx`：Leaflet 地图 + 图层管理 + NED→WGS84 坐标转换
- [ ] 新建后端节点 `system_health_publisher.py`：聚合健康状态 + psutil CPU/GPU 采集
- [ ] 实现 `useSystemHealth.ts`：订阅 `/uav/system_health`
- [ ] 实现 `HealthBar.tsx` + `StatusBadge.tsx` + `SystemHealth.tsx`
- [ ] **验收**：无人机起飞后地图上显示移动轨迹；系统健康看板显示 GPU 负载跳动

---

### Phase 5：集成测试与打磨（预计 2 天）

**目标**：全链路联调通过，UI 细节符合效果图。

**任务清单**：
- [ ] 全链路测试：输入指令 → LLM 解析 → 安全过滤 → 飞行执行 → 遥测回显
- [ ] 暗色主题对齐效果图（背景色 `#0d1117`，高亮色 `#00d26a`）
- [ ] 响应式布局验证（1920×1080 / 1440×900）
- [ ] 断线重连测试（rosbridge 掉线后前端自动恢复）
- [ ] E-STOP 压力测试（快速多次点击只触发一次）
- [ ] 性能优化：视频流延迟 < 500ms，遥测刷新无卡顿
- [ ] 编写 `README.md`：安装、启动、配置说明
- [ ] **验收**：完整演示视频录制，用于论文实验记录

---

**阶段汇总**：

| Phase | 内容 | 预计工期 | 依赖 |
|---|---|---|---|
| Phase 0 | 基础设施 | 2 天 | - |
| Phase 1 | 核心数据链路 | 3 天 | Phase 0 |
| Phase 2 | 感知视图 | 2 天 | Phase 0 |
| Phase 3 | 控制与状态机 | 1.5 天 | Phase 1 |
| Phase 4 | 地图与健康看板 | 2 天 | Phase 1 |
| Phase 5 | 集成测试与打磨 | 2 天 | Phase 1-4 |
| **总计** | | **约 12.5 天** | |

---

## 10. 验收标准与质量门控

### 功能验收

| 验收项 | 标准 |
|---|---|
| 自然语言指令发送 | 输入文字后 ≤1s 内在 RAW PLAN 看到 LLM 原始输出 |
| 决策链透明 | VALIDATED PLAN / GUARDRAIL LOGS 与后端日志内容一致 |
| 视频流稳定 | 在 AirSim 仿真运行时，视频帧率 ≥ 10fps，延迟 ≤ 1s |
| YOLO 叠层准确 | 检测框位置与视频画面中目标物体位置偏差 ≤ 10px |
| E-STOP 有效 | 点击后 ≤500ms 内无人机进入 RTL/HOLD 状态 |
| 状态机同步 | 前端状态节点高亮与后端 `/uav/state_machine` topic 值保持同步 |
| 遥测刷新 | 遥测数值以 5-10Hz 频率更新，无明显卡顿 |
| 健康看板 | GPU/CPU 负载读数与系统实际负载误差 ≤ 5% |
| 断线重连 | rosbridge 断开后前端 10s 内自动重连，状态灯正确变红再变绿 |

### 性能基准

| 指标 | 目标值 |
|---|---|
| 前端初始加载时间 | < 3s（localhost 开发环境） |
| WebSocket 消息端到端延迟 | < 200ms（LAN 环境） |
| MJPEG 视频延迟 | < 1s（640×480 @ 15fps） |
| 浏览器内存占用 | < 400MB（稳定运行 30min） |

---

## 11. 已知风险与规避策略

| 风险 | 概率 | 影响 | 规避策略 |
|---|---|---|---|
| rosbridge 消息频率过高导致前端卡顿 | 中 | 高 | 在前端对高频 topic（>10Hz）做节流（throttle），UI 刷新限制在 10Hz |
| MJPEG 视频流在 AirSim 画质设置变化时断流 | 低 | 中 | VideoStream.tsx 实现自动重连逻辑，断流后 2s 重试 |
| NED→WGS84 坐标转换精度不足 | 低 | 低 | 仿真环境使用固定起飞点 GPS 原点，误差可控；论文不依赖地图精度 |
| `px4_msgs` topic 字段在 PX4 版本间变化 | 中 | 中 | 遥测订阅做字段缺失容错处理，避免整个面板崩溃 |
| GPU 负载采集需要 `pynvml`（需 NVIDIA 驱动） | 低 | 低 | 无 GPU 时 fallback 到 "N/A" 显示，不报错 |
| 浏览器跨域（CORS）阻止 rosbridge 连接 | 低 | 高 | rosbridge 配置 `origins: ["*"]`；vite dev 配置 proxy 转发 |

---

## 附录 A：依赖包清单

### 前端
```json
{
  "dependencies": {
    "react": "^18.3.0",
    "react-dom": "^18.3.0",
    "roslib": "^1.4.0",
    "zustand": "^4.5.0",
    "leaflet": "^1.9.0",
    "react-leaflet": "^4.2.0",
    "recharts": "^2.12.0",
    "prism-react-renderer": "^2.3.0",
    "lucide-react": "^0.400.0"
  },
  "devDependencies": {
    "typescript": "^5.4.0",
    "vite": "^5.2.0",
    "@vitejs/plugin-react": "^4.3.0",
    "tailwindcss": "^3.4.0",
    "autoprefixer": "^10.4.0"
  }
}
```

### 后端 ROS 2 包
```bash
sudo apt install ros-humble-rosbridge-suite
sudo apt install ros-humble-web-video-server
pip install psutil pynvml
```

---

## 附录 B：快速启动命令

```bash
# 终端 1: 启动 WebUI 桥接层
cd /home/hw/hw-ros2/ros2
source install/setup.bash
ros2 launch hw_insight webui_bridge.launch.py

# 终端 2: 启动前端开发服务器
cd /home/hw/aeromind-webui
npm run dev
# 浏览器访问 http://localhost:5173

# 终端 3: 正常启动 hw_insight 主系统（已有 launch）
ros2 launch hw_insight hw_insight.launch.py
```

---

*文档维护：本文档随开发进度更新，每个 Phase 完成后更新对应任务清单的完成状态。*
