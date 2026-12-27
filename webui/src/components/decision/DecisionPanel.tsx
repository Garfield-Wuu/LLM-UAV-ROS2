import { useState } from 'react'
import { ShieldCheck } from 'lucide-react'
import { useMissionStore } from '../../store/missionStore'
import { JsonViewer } from './JsonViewer'
import { GuardrailLog } from './GuardrailLog'

const TABS = ['RAW PLAN', 'VALIDATED PLAN', 'GUARDRAIL LOGS'] as const
type Tab = (typeof TABS)[number]

export function DecisionPanel() {
  const [activeTab, setActiveTab] = useState<Tab>('VALIDATED PLAN')
  const rawPlan = useMissionStore((s) => s.rawPlan)
  const validatedPlan = useMissionStore((s) => s.validatedPlan)
  const blockedCount = useMissionStore((s) => s.blockedCount)

  return (
    <div className="flex flex-col h-full bg-[#0d1117]">
      {/* Header */}
      <div className="px-3 py-2 border-b border-gray-800 flex items-center justify-between shrink-0">
        <span className="text-[10px] font-semibold text-gray-400 tracking-widest uppercase">
          2. Decision Logs &amp; Safety
        </span>
        <div className="flex items-center gap-1 bg-gray-900 rounded px-2 py-0.5 border border-gray-700">
          <ShieldCheck size={10} className="text-green-400" />
          <span className="text-[10px] text-gray-300">{blockedCount} Actions Blocked</span>
        </div>
      </div>

      {/* Tabs */}
      <div className="flex border-b border-gray-800 shrink-0">
        {TABS.map((tab) => (
          <button
            key={tab}
            onClick={() => setActiveTab(tab)}
            className={`flex-1 py-1.5 text-[10px] font-semibold tracking-wide transition-colors ${
              activeTab === tab
                ? 'text-blue-400 border-b-2 border-blue-400'
                : 'text-gray-600 hover:text-gray-400'
            }`}
          >
            {tab}
          </button>
        ))}
      </div>

      {/* Content */}
      <div className="flex-1 min-h-0 bg-gray-950/50">
        {activeTab === 'RAW PLAN' && (
          <JsonViewer data={rawPlan || null} height="h-full" />
        )}
        {activeTab === 'VALIDATED PLAN' && (
          <JsonViewer data={validatedPlan} height="h-full" />
        )}
        {activeTab === 'GUARDRAIL LOGS' && <GuardrailLog />}
      </div>
    </div>
  )
}
