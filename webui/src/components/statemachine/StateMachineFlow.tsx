import { ChevronRight } from 'lucide-react'
import { useMissionStore } from '../../store/missionStore'
import { useStateMachine } from '../../hooks/useStateMachine'
import type { StateMachineState } from '../../types/mission'

// 主流程：线性展示，包含视觉搜索 FINDING
const MAIN_FLOW: StateMachineState[] = [
  'IDLE', 'PARSING', 'FINDING', 'GOING', 'AVOIDANCE', 'COMPLETED',
]

// 侧边状态：随时可能切入
const SIDE_STATES: StateMachineState[] = ['HOVER', 'LANDING', 'RTL', 'FAILSAFE']

function stateColor(s: StateMachineState, active: boolean) {
  if (!active) return 'bg-gray-900 border-gray-700 text-gray-500'
  switch (s) {
    case 'FAILSAFE': return 'bg-red-600 border-red-400 text-white shadow-lg shadow-red-500/50 animate-pulse'
    case 'HOVER':
    case 'LANDING':
    case 'RTL':      return 'bg-yellow-500 border-yellow-400 text-black shadow-lg shadow-yellow-500/40'
    case 'FINDING':  return 'bg-purple-500 border-purple-400 text-white shadow-lg shadow-purple-500/40'
    case 'GOING':    return 'bg-blue-500 border-blue-400 text-white shadow-lg shadow-blue-500/40'
    case 'COMPLETED':return 'bg-green-500 border-green-400 text-black shadow-lg shadow-green-500/40'
    default:         return 'bg-green-500 border-green-400 text-black shadow-lg shadow-green-500/40'
  }
}

export function StateMachineFlow() {
  useStateMachine()
  const current = useMissionStore((s) => s.stateMachine)
  const isFailsafe = current === 'FAILSAFE'

  return (
    <div
      className={`flex flex-col h-full bg-[#0d1117] transition-all ${
        isFailsafe ? 'ring-2 ring-red-600 ring-inset' : ''
      }`}
    >
      <div className="px-3 py-2 border-b border-gray-800 shrink-0 flex items-center justify-between">
        <span className="text-[10px] font-semibold text-gray-400 tracking-widest uppercase">
          5. State Machine
        </span>
        {isFailsafe && (
          <span className="text-[10px] font-bold text-red-400 animate-pulse tracking-widest">
            ⚠ FAILSAFE
          </span>
        )}
      </div>

      {/* Main flow */}
      <div className="flex-1 flex items-center justify-center px-2 gap-1 overflow-x-auto">
        {MAIN_FLOW.map((state, i) => {
          const active = current === state
          return (
            <div key={state} className="flex items-center gap-1 shrink-0">
              <div className={`px-2 py-1 rounded text-[10px] font-bold border transition-all ${stateColor(state, active)}`}>
                {state}
              </div>
              {i < MAIN_FLOW.length - 1 && (
                <ChevronRight
                  size={12}
                  className={active ? 'text-green-400' : 'text-gray-700'}
                />
              )}
            </div>
          )
        })}

        {/* Side states */}
        <div className="ml-2 flex gap-1">
          {SIDE_STATES.map((s) => (
            <div
              key={s}
              className={`px-2 py-1 rounded text-[10px] font-bold border transition-all ${stateColor(s, current === s)}`}
            >
              {s}
            </div>
          ))}
        </div>
      </div>

      <div className="text-center text-[10px] text-gray-700 pb-1">
        {current === 'IDLE' ? 'Awaiting command' : `Current: ${current}`}
      </div>
    </div>
  )
}
