import { useState } from 'react'
import { RefreshCw } from 'lucide-react'
import { publishString } from '../../lib/rosbridge'
import { TOPIC_YOLO_PROMPT } from '../../lib/topicNames'
import { useConnectionStore } from '../../store/connectionStore'

export function YoloPromptInput() {
  const connected = useConnectionStore((s) => s.connected)
  const [prompt, setPrompt] = useState('person, red clothing')
  const [sent, setSent] = useState(false)

  function handleUpdate() {
    if (!connected || !publishString(TOPIC_YOLO_PROMPT, prompt)) return
    setSent(true)
    setTimeout(() => setSent(false), 1500)
  }

  return (
    <div className="flex items-center gap-2 px-2 py-1.5 border-b border-gray-800 bg-gray-900/50">
      <span className="text-[10px] text-gray-500 shrink-0">YOLO Prompt:</span>
      <input
        value={prompt}
        onChange={(e) => setPrompt(e.target.value)}
        onKeyDown={(e) => e.key === 'Enter' && handleUpdate()}
        className="flex-1 bg-transparent border border-gray-700 rounded px-2 py-0.5 text-xs text-gray-200 focus:outline-none focus:border-blue-500 font-mono"
      />
      <button
        disabled={!connected}
        onClick={handleUpdate}
        className={`flex items-center gap-1 text-[10px] px-2 py-1 rounded transition-colors ${
          sent ? 'bg-green-700 text-white' : 'bg-blue-700 hover:bg-blue-600 text-white'
        }`}
      >
        <RefreshCw size={10} className={sent ? 'animate-spin' : ''} />
        {sent ? 'Sent!' : 'Update Prompt'}
      </button>
    </div>
  )
}
