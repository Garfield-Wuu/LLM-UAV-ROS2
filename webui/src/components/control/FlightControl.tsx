import { useState } from 'react'
import { AlertOctagon, PauseCircle, Cpu, Sliders } from 'lucide-react'
import { publishBool, publishString } from '../../lib/rosbridge'
import { TOPIC_EMERGENCY_STOP, TOPIC_MODE_OVERRIDE } from '../../lib/topicNames'
import { useConnectionStore } from '../../store/connectionStore'

type FlightMode = 'HOLD' | 'OFFBOARD' | 'MANUAL_TRIM'

export function FlightControl() {
  const connected = useConnectionStore((s) => s.connected)
  const [activeMode, setActiveMode] = useState<FlightMode | null>(null)
  const [estopConfirm, setEstopConfirm] = useState(false)
  const [countdown, setCountdown] = useState(0)

  function handleEstop() {
    if (!estopConfirm) {
      setEstopConfirm(true)
      let c = 3
      setCountdown(c)
      const timer = setInterval(() => {
        c--
        setCountdown(c)
        if (c <= 0) {
          clearInterval(timer)
          setEstopConfirm(false)
        }
      }, 1000)
    } else {
      publishBool(TOPIC_EMERGENCY_STOP, true)
      setEstopConfirm(false)
    }
  }

  function handleMode(mode: FlightMode) {
    if (publishString(TOPIC_MODE_OVERRIDE, mode)) setActiveMode(mode)
  }

  return (
    <div className="flex flex-col h-full bg-[#0d1117]">
      <div className="px-3 py-2 border-b border-gray-800 shrink-0">
        <span className="text-[10px] font-semibold text-gray-400 tracking-widest uppercase">
          4. Flight Modes &amp; Override
        </span>
      </div>

      <div className="flex-1 flex items-center gap-2 px-3 py-2">
        {/* E-STOP */}
        <button
          disabled={!connected}
          onClick={handleEstop}
          className={`flex-none flex flex-col items-center justify-center gap-1 h-14 px-4 rounded-lg border-2 font-bold text-xs transition-all ${
            estopConfirm
              ? 'bg-red-600 border-red-400 text-white animate-pulse'
              : 'bg-red-900/60 border-red-600 text-red-300 hover:bg-red-800/80'
          }`}
        >
          <AlertOctagon size={18} />
          <span>
            {estopConfirm
              ? `CONFIRM (${countdown}s)`
              : 'E-STOP / RTL'}
          </span>
        </button>

        {/* Mode buttons */}
        <div className="flex flex-1 gap-2">
          {([
            { mode: 'HOLD' as FlightMode, icon: PauseCircle, color: 'orange' as const },
            { mode: 'OFFBOARD' as FlightMode, icon: Cpu, color: 'green' as const },
            { mode: 'MANUAL_TRIM' as FlightMode, icon: Sliders, color: 'gray' as const },
          ]).map(({ mode, icon: Icon, color }) => {
            const active = activeMode === mode
            const colorMap: Record<'orange' | 'green' | 'gray', string> = {
              orange: active ? 'bg-orange-700 border-orange-500 text-white' : 'bg-gray-900 border-gray-700 text-gray-400 hover:border-orange-700',
              green:  active ? 'bg-green-700 border-green-500 text-white'  : 'bg-gray-900 border-gray-700 text-gray-400 hover:border-green-700',
              gray:   active ? 'bg-gray-600 border-gray-400 text-white'   : 'bg-gray-900 border-gray-700 text-gray-400 hover:border-gray-500',
            }
            return (
              <button
                key={mode}
                disabled={!connected}
                onClick={() => handleMode(mode)}
                className={`flex-1 flex flex-col items-center justify-center gap-1 h-14 rounded-lg border text-xs font-semibold transition-colors ${colorMap[color]}`}
              >
                <Icon size={14} />
                <span>{mode.replace('_', ' ')}</span>
              </button>
            )
          })}
        </div>
      </div>
    </div>
  )
}
