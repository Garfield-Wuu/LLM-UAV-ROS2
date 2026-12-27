export interface ChatMessage {
  id: string
  role: 'user' | 'system'
  content: string
  timestamp: number
}

export interface ValidatedPlan {
  task_id?: string
  task_type?: string
  intent?: string
  target_prompt?: string
  target?: { x?: number; y?: number; z?: number }
  safe_bounds?: number[]
  max_speed?: number
  [key: string]: unknown
}

export interface GuardrailEntry {
  id: string
  timestamp: number
  reason: string
  raw_action?: string
}

export type StateMachineState =
  | 'IDLE'
  | 'PARSING'
  | 'FINDING'
  | 'GOING'
  | 'AVOIDANCE'
  | 'HOVER'
  | 'LANDING'
  | 'RTL'
  | 'FAILSAFE'
  | 'COMPLETED'
