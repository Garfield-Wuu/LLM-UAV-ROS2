import { useTelemetryStore } from '../../store/telemetryStore'
import { useTelemetry } from '../../hooks/useTelemetry'

interface RowProps {
  label: string
  value: string
  warn?: boolean
  danger?: boolean
}

function TelRow({ label, value, warn, danger }: RowProps) {
  const color = danger ? 'text-red-400 animate-pulse' : warn ? 'text-yellow-400' : 'text-green-300'
  return (
    <div className="flex items-center justify-between py-1 border-b border-gray-800/60">
      <span className="text-gray-500 text-xs">{label}</span>
      <span className={`text-xs font-semibold tabular-nums ${color}`}>{value}</span>
    </div>
  )
}

export function TelemetryPanel() {
  useTelemetry()
  const t = useTelemetryStore((s) => s.telemetry)
  const speed = Math.sqrt(t.vx ** 2 + t.vy ** 2 + t.vz ** 2)

  return (
    <div className="flex flex-col h-full bg-[#0d1117]">
      <div className="px-3 py-2 border-b border-gray-800 shrink-0">
        <span className="text-[10px] font-semibold text-gray-400 tracking-widest uppercase">
          6. Flight Telemetry
        </span>
      </div>
      <div className="flex-1 px-3 py-1 overflow-auto">
        <TelRow
          label="Altitude (Z-NED)"
          value={`${t.altitude.toFixed(1)}m`}
          warn={t.altitude < 0.3 && t.altitude !== 0}
        />
        <TelRow
          label="Velocity"
          value={`[${t.vx.toFixed(2)}, ${t.vy.toFixed(2)}, ${t.vz.toFixed(2)}] m/s`}
          warn={speed > 5}
        />
        <TelRow
          label="Position (NED)"
          value={`[${t.x.toFixed(1)}, ${t.y.toFixed(1)}, ${t.z.toFixed(1)}]`}
        />
        <TelRow
          label="Heading"
          value={`${t.heading}°`}
        />
        <TelRow
          label="Battery"
          value={`${t.battery}%`}
          warn={t.battery < 30}
          danger={t.battery < 20}
        />
      </div>
    </div>
  )
}
