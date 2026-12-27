interface JsonViewerProps {
  data: string | object | null
  height?: string
}

function colorize(json: string) {
  // Keep all model output as text nodes, including unparseable responses.
  const tokens = /("(?:\\.|[^"\\])*"(?:\s*:)?|\b(?:true|false|null)\b|-?\d+(?:\.\d*)?(?:[eE][+-]?\d+)?)/g
  return json.split(tokens).map((token, index) => {
    if (index % 2 === 0) return token
    let cls: string
    if (token.startsWith('"')) {
      cls = token.endsWith(':') ? 'text-purple-300' : 'text-green-300'
    } else if (token === 'true' || token === 'false') {
      cls = 'text-yellow-300'
    } else if (token === 'null') {
      cls = 'text-red-300'
    } else {
      cls = 'text-cyan-300'
    }
    return <span className={cls} key={index}>{token}</span>
  })
}

export function JsonViewer({ data, height = 'h-full' }: JsonViewerProps) {
  if (!data) {
    return (
      <div className={`${height} flex items-center justify-center text-gray-600 text-xs`}>
        — waiting for data —
      </div>
    )
  }

  let formatted: string
  try {
    const obj = typeof data === 'string' ? JSON.parse(data) : data
    formatted = JSON.stringify(obj, null, 2)
  } catch {
    formatted = typeof data === 'string' ? data : String(data)
  }

  return (
    <div className={`${height} overflow-auto`}>
      <pre className="text-[11px] leading-relaxed p-2 font-mono">{colorize(formatted)}</pre>
    </div>
  )
}
