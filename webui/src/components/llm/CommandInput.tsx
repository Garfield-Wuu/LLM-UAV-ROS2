import { useState, useRef, type KeyboardEvent } from 'react'
import { Send } from 'lucide-react'
import { publishString } from '../../lib/rosbridge'
import { TOPIC_USER_COMMAND } from '../../lib/topicNames'
import { useMissionStore } from '../../store/missionStore'
import { useConnectionStore } from '../../store/connectionStore'

export function CommandInput() {
  const [text, setText] = useState('')
  const [isJson, setIsJson] = useState(false)
  const textareaRef = useRef<HTMLTextAreaElement>(null)
  const addChat = useMissionStore((s) => s.addChat)
  const connected = useConnectionStore((s) => s.connected)

  function send() {
    const trimmed = text.trim()
    if (!trimmed || !connected || !publishString(TOPIC_USER_COMMAND, trimmed)) return
    addChat({ id: crypto.randomUUID(), role: 'user', content: trimmed, timestamp: Date.now() })
    setText('')
  }

  function onKeyDown(e: KeyboardEvent<HTMLTextAreaElement>) {
    if (e.key === 'Enter' && !e.shiftKey) {
      e.preventDefault()
      send()
    }
  }

  return (
    <div className="border-t border-gray-800 p-2">
      {/* Mode toggle */}
      <div className="flex gap-1 mb-2">
        {(['Natural Language', 'JSON'] as const).map((mode) => {
          const active = (mode === 'JSON') === isJson
          return (
            <button
              key={mode}
              onClick={() => setIsJson(mode === 'JSON')}
              className={`text-[10px] px-2 py-0.5 rounded border transition-colors ${
                active
                  ? 'bg-blue-600 border-blue-500 text-white'
                  : 'bg-transparent border-gray-700 text-gray-500 hover:border-gray-500'
              }`}
            >
              {mode}
            </button>
          )
        })}
        {!connected && (
          <span className="ml-auto text-[10px] text-red-400">● ROS Offline</span>
        )}
      </div>
      <div className="flex gap-2 items-end">
        <textarea
          ref={textareaRef}
          value={text}
          onChange={(e) => setText(e.target.value)}
          onKeyDown={onKeyDown}
          rows={2}
          placeholder={isJson ? '{"task_type": "TAKEOFF", "altitude": 5}' : 'Type a message...'}
          className="flex-1 bg-gray-900 border border-gray-700 rounded px-2 py-1.5 text-xs text-gray-200 placeholder-gray-600 resize-none focus:outline-none focus:border-blue-500 font-mono"
        />
        <button
          onClick={send}
          disabled={!connected || !text.trim()}
          className="p-2 bg-blue-600 hover:bg-blue-500 disabled:bg-gray-700 disabled:text-gray-600 text-white rounded transition-colors"
        >
          <Send size={14} />
        </button>
      </div>
    </div>
  )
}
