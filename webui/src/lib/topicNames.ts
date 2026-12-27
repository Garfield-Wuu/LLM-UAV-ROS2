// All ROS 2 topic name constants — single source of truth

// ── Inbound (frontend subscribes) ──────────────────────────────
export const TOPIC_LLM_RAW_PLAN     = '/uav/llm_raw_plan'
export const TOPIC_VALIDATED_PLAN   = '/uav/validated_plan'
export const TOPIC_GUARDRAIL_LOG    = '/uav/guardrail_log'
export const TOPIC_STATE_MACHINE    = '/uav/state_machine'
export const TOPIC_SYSTEM_HEALTH    = '/uav/system_health'
export const TOPIC_DETECTIONS       = '/uav/detections_2d'          // yolo_world_detector 实际发布名
export const TOPIC_TARGET_GROUNDING = '/uav/semantic_targets_world' // semantic_target_tf_node 发布名

// PX4 telemetry
export const TOPIC_LOCAL_POSITION   = '/fmu/out/vehicle_local_position'
export const TOPIC_ATTITUDE         = '/fmu/out/vehicle_attitude'
export const TOPIC_BATTERY          = '/fmu/out/battery_status'
export const TOPIC_VEHICLE_STATUS   = '/fmu/out/vehicle_status'

// ── Outbound (frontend publishes) ──────────────────────────────
export const TOPIC_USER_COMMAND     = '/uav/user_command'
export const TOPIC_YOLO_PROMPT      = '/uav/target_query'           // yolo_world_detector 监听名
export const TOPIC_EMERGENCY_STOP   = '/uav/emergency_stop'
export const TOPIC_MODE_OVERRIDE    = '/uav/mode_override'

// ── Video stream — AirSim 实际 topic 名 ────────────────────────
export const VIDEO_BASE_URL         = 'http://localhost:8080'
export const VIDEO_TOPIC_RGB        = '/airsim_node/PX4/CameraDepth1/Scene'
export const VIDEO_TOPIC_DEPTH      = '/airsim_node/PX4/CameraDepth1/DepthPlanar'
export const ROSBRIDGE_URL          = 'ws://localhost:9090'
