import { useHealthStore } from '../../store/healthStore'
import { useSystemHealth } from '../../hooks/useSystemHealth'
import type { HealthLevel } from '../../types/health'

function StatusDot({ level }: { level: HealthLevel }) {
  const c =
    level === 'high'    ? 'bg-green-400' :
    level === 'medium'  ? 'bg-yellow-400' :
    /* low / offline */   'bg-red-500'
  return <span className={`inline-block w-2 h-2 rounded-full ${c}`} />
}

function HealthBar({ value, label }: { value: number; label: string }) {
  const color = value > 80 ? 'bg-red-500' : value > 60 ? 'bg-yellow-500' : 'bg-green-500'
  return (
    <div className="flex items-center gap-2 py-1">
      <span className="text-gray-500 text-xs w-16 shrink-0">{label}</span>
      <div className="flex-1 h-2 bg-gray-800 rounded overflow-hidden">
        <div
          className={`h-full rounded transition-all duration-500 ${color}`}
          style={{ width: `${value}%` }}
        />
      </div>
      <span className="text-xs text-gray-400 tabular-nums w-8 text-right">{value}%</span>
    </div>
  )
}

function NodeRow({
  name,
  level,
  extra,
}: {
  name: string
  level: HealthLevel
  extra?: string
}) {
  const levelText =
    level === 'high'   ? 'High'    :
    level === 'medium' ? 'Med'     :
    level === 'offline'? 'Offline' : 'Low'
  const textColor =
    level === 'high'   ? 'text-green-400'  :
    level === 'medium' ? 'text-yellow-400' : 'text-red-400'
  return (
    <div className="flex items-center gap-2 py-1">
      <span className="text-gray-500 text-xs flex-1 truncate">{name}</span>
      {extra && (
        <span className="text-[10px] text-gray-600 truncate max-w-[80px]">{extra}</span>
      )}
      <div className="flex items-center gap-1 shrink-0 w-14 justify-end">
        <StatusDot level={level} />
        <span className={`text-xs ${textColor}`}>{levelText}</span>
      </div>
    </div>
  )
}

export function SystemHealth() {
  useSystemHealth()
  const h = useHealthStore((s) => s.health)

  // LLM 行副标题：显示 "Groq · llama-3.3-70b" 或 "Ollama · qwen3:30b"
  const llmExtra = h.llm_backend.model && h.llm_backend.model !== '—'
    ? `${h.llm_backend.provider ?? ''} · ${h.llm_backend.model}`
    : undefined

  return (
    <div className="flex flex-col h-full bg-[#0d1117]">
      <div className="px-3 py-2 border-b border-gray-800 shrink-0">
        <span className="text-[10px] font-semibold text-gray-400 tracking-widest uppercase">
          8. System Health
        </span>
      </div>
      <div className="flex-1 overflow-auto px-3 py-1">
        <NodeRow
          name="ROS 2 Core"
          level={h.ros2_core.status}
          extra={h.ros2_core.latency_ms ? `${h.ros2_core.latency_ms}ms` : undefined}
        />
        <NodeRow
          name="Micro-XRCE"
          level={h.micro_xrce.status}
          extra={h.micro_xrce.latency_ms ? `${h.micro_xrce.latency_ms}ms` : undefined}
        />
        <NodeRow
          name="YOLO Node"
          level={h.yolo_node.status}
          extra={h.yolo_node.fps ? `${h.yolo_node.fps.toFixed(1)}fps` : undefined}
        />
        <NodeRow
          name="LLM Backend"
          level={h.llm_backend.status}
          extra={llmExtra}
        />
        <div className="border-t border-gray-800 mt-1 pt-1">
          <HealthBar value={h.gpu_load} label="GPU Load" />
          <HealthBar value={h.cpu_load} label="CPU Load" />
        </div>
      </div>
    </div>
  )
}
