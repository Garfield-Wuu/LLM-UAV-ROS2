import { useEffect, useRef } from 'react'
import { useMissionStore } from '../../store/missionStore'
import { useDecisionLogs } from '../../hooks/useDecisionLogs'
import { ChatMessageBubble } from './ChatMessage'
import { CommandInput } from './CommandInput'

export function CommandCenter() {
  useDecisionLogs()
  const chatHistory = useMissionStore((s) => s.chatHistory)
  const rawPlan = useMissionStore((s) => s.rawPlan)
  const endRef = useRef<HTMLDivElement>(null)

  // Echo LLM responses into chat
  const prevRaw = useRef('')
  useEffect(() => {
    if (rawPlan && rawPlan !== prevRaw.current) {
      prevRaw.current = rawPlan
      useMissionStore.getState().addChat({
        id: crypto.randomUUID(),
        role: 'system',
        content: rawPlan,
        timestamp: Date.now(),
      })
    }
  }, [rawPlan])

  useEffect(() => {
    endRef.current?.scrollIntoView({ behavior: 'smooth' })
  }, [chatHistory])

  return (
    <div className="flex flex-col h-full bg-[#0d1117]">
      {/* Header */}
      <div className="px-3 py-2 border-b border-gray-800 shrink-0">
        <span className="text-[10px] font-semibold text-gray-400 tracking-widest uppercase">
          1. LLM Command Center
        </span>
      </div>

      {/* Chat history */}
      <div className="flex-1 overflow-y-auto p-3 min-h-0">
        {chatHistory.length === 0 && (
          <div className="text-center text-gray-600 text-xs mt-8">
            Send a command to get started
          </div>
        )}
        {chatHistory.map((msg) => (
          <ChatMessageBubble key={msg.id} msg={msg} />
        ))}
        <div ref={endRef} />
      </div>

      <CommandInput />
    </div>
  )
}
