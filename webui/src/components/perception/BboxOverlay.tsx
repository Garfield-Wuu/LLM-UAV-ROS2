// YOLO 实际输出格式（yolo_world_detector.py）：
// { label, score, bbox: { x_min, y_min, x_max, y_max } }
export interface Detection {
  label: string
  score: number
  bbox: { x_min: number; y_min: number; x_max: number; y_max: number }
}

interface BboxOverlayProps {
  detections: Detection[]
  imgWidth: number
  imgHeight: number
  containerWidth: number
  containerHeight: number
}

const COLORS = ['#00d26a', '#ff6b35', '#4e9af1', '#f6c90e', '#e05af6']

export function BboxOverlay({
  detections,
  imgWidth,
  imgHeight,
  containerWidth,
  containerHeight,
}: BboxOverlayProps) {
  if (!imgWidth || !imgHeight || !containerWidth || !containerHeight) return null

  const scaleX = containerWidth / imgWidth
  const scaleY = containerHeight / imgHeight

  return (
    <div className="absolute inset-0 pointer-events-none">
      {detections.map((det, i) => {
        const color = COLORS[i % COLORS.length]
        const { x_min, y_min, x_max, y_max } = det.bbox
        const left   = x_min * scaleX
        const top    = y_min * scaleY
        const width  = (x_max - x_min) * scaleX
        const height = (y_max - y_min) * scaleY

        return (
          <div
            key={i}
            style={{ left, top, width, height, borderColor: color }}
            className="absolute border-2"
          >
            <div
              style={{ backgroundColor: color }}
              className="absolute -top-5 left-0 px-1 py-0 text-[10px] font-bold text-black whitespace-nowrap"
            >
              {det.label} {Math.round(det.score * 100)}%
            </div>
          </div>
        )
      })}
    </div>
  )
}
