import type { ChatMessage as Msg } from '../../types/mission'

export function ChatMessageBubble({ msg }: { msg: Msg }) {
  const isUser = msg.role === 'user'
  return (
    <div className={`flex ${isUser ? 'justify-end' : 'justify-start'} mb-2`}>
      <div
        className={`max-w-[85%] px-3 py-2 rounded-lg text-xs leading-relaxed ${
          isUser
            ? 'bg-blue-600 text-white rounded-br-none'
            : 'bg-gray-800 text-gray-200 rounded-bl-none border border-gray-700'
        }`}
      >
        {!isUser && (
          <div className="text-[10px] text-gray-500 mb-1 font-semibold">
            AeroMind
          </div>
        )}
        <pre className="whitespace-pre-wrap font-mono">{msg.content}</pre>
        <div className="text-[10px] text-gray-400 mt-1 text-right">
          {new Date(msg.timestamp).toLocaleTimeString('en-US', { hour12: false })}
        </div>
      </div>
    </div>
  )
}
