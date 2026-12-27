export type HealthLevel = 'high' | 'medium' | 'low' | 'offline'

export interface NodeHealth {
  status: HealthLevel
  latency_ms?: number
  fps?: number
  last_response_ms?: number
}

export interface LlmHealth extends NodeHealth {
  provider?: string   // 'Groq' | 'Ollama'
  model?: string      // 实际模型名，如 'llama-3.3-70b-versatile'
}

export interface SystemHealth {
  ros2_core: NodeHealth
  micro_xrce: NodeHealth
  yolo_node: NodeHealth
  llm_backend: LlmHealth
  gpu_load: number
  cpu_load: number
}

export const DEFAULT_HEALTH: SystemHealth = {
  ros2_core:   { status: 'offline' },
  micro_xrce:  { status: 'offline' },
  yolo_node:   { status: 'offline' },
  llm_backend: { status: 'offline', provider: '—', model: '—' },
  gpu_load: 0,
  cpu_load: 0,
}
