import { useState, useRef, useEffect } from 'react'
import { subscribeTopic } from '../../lib/rosbridge'
import { TOPIC_DETECTIONS, VIDEO_BASE_URL, VIDEO_TOPIC_RGB, VIDEO_TOPIC_DEPTH } from '../../lib/topicNames'
import { BboxOverlay, type Detection } from './BboxOverlay'
import { YoloPromptInput } from './YoloPromptInput'

type ViewMode = 'RGB Feed' | 'Depth Map' | 'EGO-Planner (Local Path)'

const VIEW_TOPICS: Record<ViewMode, string> = {
  'RGB Feed':               VIDEO_TOPIC_RGB,
  'Depth Map':              VIDEO_TOPIC_DEPTH,
  'EGO-Planner (Local Path)': VIDEO_TOPIC_RGB,  // EGO-Planner 暂用 RGB feed
}

// YOLO 实际 JSON 格式（来自 yolo_world_detector.py）：
// { frame_id, stamp, detections: [{ label, score, bbox:{x_min,y_min,x_max,y_max} }] }
interface YoloMessage {
  frame_id?: string
  detections: Detection[]
}

export function PerceptionFeed() {
  const [viewMode, setViewMode] = useState<ViewMode>('RGB Feed')
  const [detections, setDetections] = useState<Detection[]>([])
  const [imgLoaded, setImgLoaded] = useState(false)

  // 图像固有分辨率（AirSim 默认 640×480）
  const [imgSize] = useState({ w: 640, h: 480 })
  const containerRef = useRef<HTMLDivElement>(null)
  const [containerSize, setContainerSize] = useState({ w: 0, h: 0 })

  const topic    = VIEW_TOPICS[viewMode]
  const streamUrl = `${VIDEO_BASE_URL}/stream?topic=${encodeURIComponent(topic)}&quality=60&type=mjpeg`

  // 订阅 YOLO 检测结果
  useEffect(() => {
    const unsub = subscribeTopic<{ data: string }>(
      TOPIC_DETECTIONS,
      'std_msgs/msg/String',
      (msg) => {
        try {
          const parsed: YoloMessage = JSON.parse(msg.data)
          setDetections(parsed.detections ?? [])
        } catch {
          setDetections([])
        }
      },
    )
    return unsub
  }, [])

  // 监听容器尺寸变化（用于 BBox 坐标缩放）
  useEffect(() => {
    const obs = new ResizeObserver((entries) => {
      const { width, height } = entries[0].contentRect
      setContainerSize({ w: width, h: height })
    })
    if (containerRef.current) obs.observe(containerRef.current)
    return () => obs.disconnect()
  }, [])

  // 切换视图时清除旧检测框
  function switchView(mode: ViewMode) {
    if (viewMode === mode) return
    setDetections([])
    if (topic !== VIEW_TOPICS[mode]) setImgLoaded(false)
    setViewMode(mode)
  }

  return (
    <div className="flex flex-col h-full bg-[#0d1117]">
      {/* Header */}
      <div className="px-3 py-2 border-b border-gray-800 shrink-0">
        <span className="text-[10px] font-semibold text-gray-400 tracking-widest uppercase">
          3. Perception Feed &amp; Object Detection
        </span>
      </div>

      <YoloPromptInput />

      {/* Video + BBox overlay */}
      <div ref={containerRef} className="relative flex-1 bg-black overflow-hidden min-h-0">
        {/* 离线占位 */}
        {!imgLoaded && (
          <div className="absolute inset-0 flex items-center justify-center text-gray-700 text-xs z-10">
            <div className="text-center">
              <div className="text-2xl mb-1">📷</div>
              <div>Camera feed offline</div>
              <div className="text-[10px] mt-1 text-gray-600">{topic}</div>
            </div>
          </div>
        )}

        <img
          key={streamUrl}
          src={streamUrl}
          alt="UAV camera feed"
          className="w-full h-full object-cover"
          onLoad={() => setImgLoaded(true)}
          onError={() => setImgLoaded(false)}
        />

        {imgLoaded && (
          <BboxOverlay
            detections={detections}
            imgWidth={imgSize.w}
            imgHeight={imgSize.h}
            containerWidth={containerSize.w}
            containerHeight={containerSize.h}
          />
        )}
      </div>

      {/* View switcher */}
      <div className="flex gap-1 p-2 border-t border-gray-800 shrink-0">
        {(Object.keys(VIEW_TOPICS) as ViewMode[]).map((mode) => (
          <button
            key={mode}
            onClick={() => switchView(mode)}
            className={`flex-1 py-1 text-[10px] rounded transition-colors ${
              viewMode === mode
                ? 'bg-blue-700 text-white'
                : 'bg-gray-800 text-gray-400 hover:bg-gray-700'
            }`}
          >
            {mode}
          </button>
        ))}
      </div>
    </div>
  )
}
