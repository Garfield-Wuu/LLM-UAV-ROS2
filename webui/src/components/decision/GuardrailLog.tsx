import { ShieldAlert } from 'lucide-react'
import { useMissionStore } from '../../store/missionStore'

export function GuardrailLog() {
  const logs = useMissionStore((s) => s.guardrailLogs)

  if (logs.length === 0) {
    return (
      <div className="h-full flex items-center justify-center text-gray-600 text-xs">
        No blocked actions
      </div>
    )
  }

  return (
    <div className="h-full overflow-y-auto p-2 space-y-1">
      {[...logs].reverse().map((entry) => (
        <div
          key={entry.id}
          className="flex items-start gap-2 bg-red-950/30 border border-red-900/40 rounded px-2 py-1.5"
        >
          <ShieldAlert size={12} className="text-red-400 mt-0.5 shrink-0" />
          <div>
            <div className="text-[10px] text-gray-500">
              {new Date(entry.timestamp).toLocaleTimeString('en-US', { hour12: false })}
            </div>
            <div className="text-xs text-red-300">{entry.reason}</div>
          </div>
        </div>
      ))}
    </div>
  )
}
