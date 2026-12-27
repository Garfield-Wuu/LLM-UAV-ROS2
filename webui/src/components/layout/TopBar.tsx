import { useEffect, useState } from 'react'
import { useConnectionStore } from '../../store/connectionStore'
import { useHealthStore } from '../../store/healthStore'

interface StatusDotProps {
  label: string
  value: string
  ok: boolean
  warn?: boolean
}

function StatusDot({ label, value, ok, warn }: StatusDotProps) {
  const color    = ok ? 'bg-green-400' : warn ? 'bg-yellow-400' : 'bg-red-500'
  const txtColor = ok ? 'text-green-400' : warn ? 'text-yellow-400' : 'text-red-400'
  return (
    <div className="flex items-center gap-1.5">
      <span className={`w-2 h-2 rounded-full ${color} shadow-sm`} />
      <span className="text-gray-400 text-xs">{label}:</span>
      <span className={`text-xs font-semibold ${txtColor}`}>{value}</span>
    </div>
  )
}

export function TopBar() {
  const connected = useConnectionStore((s) => s.connected)
  const llm = useHealthStore((s) => s.health.llm_backend)
  const [now, setNow] = useState(
    new Date().toLocaleTimeString('en-US', { hour12: false }),
  )

  useEffect(() => {
    const id = setInterval(
      () => setNow(new Date().toLocaleTimeString('en-US', { hour12: false })),
      1000,
    )
    return () => clearInterval(id)
  }, [])

  const llmOnline = connected && (llm.status === 'high' || llm.status === 'medium')
  const llmLabel  = llmOnline && llm.model && llm.model !== '—'
    ? `${llm.provider ?? ''}/${llm.model}`
    : 'OFFLINE'

  return (
    <div className="flex items-center justify-between px-4 py-0 bg-[#0a0e14] border-b border-gray-800 h-12 shrink-0">

      {/* ── Brand ─────────────────────────────────────────────────────────── */}
      <div className="flex items-center gap-3">
        {/* MUST 校徽 */}
        <img
          src="/must-logo.png"
          alt="MUST"
          className="h-9 w-auto object-contain rounded"
        />

        {/* 分隔线 */}
        <div className="w-px h-7 bg-gray-700" />

        {/* 系统名 */}
        <div className="leading-none">
          <div className="text-sm font-bold text-white tracking-wide">
            LLM Autonomous UAV Decision System
          </div>
        </div>
      </div>

      {/* ── Status dots ───────────────────────────────────────────────────── */}
      <div className="flex items-center gap-4">
        <StatusDot
          label="ROS bridge"
          value={connected ? 'CONNECTED' : 'DISCONNECTED'}
          ok={connected}
        />
        <StatusDot
          label="LLM"
          value={llmLabel}
          ok={llmOnline}
          warn={!llmOnline && connected}
        />
      </div>

      {/* ── Clock ─────────────────────────────────────────────────────────── */}
      <div className="text-xs text-gray-400 tabular-nums">{now}</div>
    </div>
  )
}
