import { useRosBridge } from './hooks/useRosBridge'
import { TopBar } from './components/layout/TopBar'
import { CommandCenter } from './components/llm/CommandCenter'
import { DecisionPanel } from './components/decision/DecisionPanel'
import { PerceptionFeed } from './components/perception/PerceptionFeed'
import { FlightControl } from './components/control/FlightControl'
import { StateMachineFlow } from './components/statemachine/StateMachineFlow'
import { TelemetryPanel } from './components/telemetry/TelemetryPanel'
import { MissionMap } from './components/map/MissionMap'
import { SystemHealth } from './components/health/SystemHealth'

function Panel({
  children,
  className = '',
  style,
}: {
  children: React.ReactNode
  className?: string
  style?: React.CSSProperties
}) {
  return (
    <div
      style={style}
      className={`border border-gray-800 rounded bg-[#0d1117] overflow-hidden ${className}`}
    >
      {children}
    </div>
  )
}

export default function App() {
  useRosBridge()

  return (
    <div className="flex flex-col h-screen w-screen overflow-hidden bg-[#080c10]">
      <TopBar />

      {/* Three-column grid */}
      <div
        className="flex-1 grid gap-1.5 p-1.5 min-h-0"
        style={{ gridTemplateColumns: '1fr 1.4fr 1fr' }}
      >
        {/* ── Column 1: Interaction & Decision ── */}
        <div className="flex flex-col gap-1.5 min-h-0">
          <Panel className="flex-1">
            <CommandCenter />
          </Panel>
          <Panel style={{ height: '38%' } as React.CSSProperties}>
            <DecisionPanel />
          </Panel>
        </div>

        {/* ── Column 2: Perception & Execution ── */}
        <div className="flex flex-col gap-1.5 min-h-0">
          <Panel className="flex-1">
            <PerceptionFeed />
          </Panel>
          <Panel style={{ height: '112px' } as React.CSSProperties}>
            <FlightControl />
          </Panel>
          <Panel style={{ height: '76px' } as React.CSSProperties}>
            <StateMachineFlow />
          </Panel>
        </div>

        {/* ── Column 3: Telemetry, Map & Health ── */}
        <div className="flex flex-col gap-1.5 min-h-0">
          <Panel style={{ height: '140px' } as React.CSSProperties}>
            <TelemetryPanel />
          </Panel>
          <Panel className="flex-1">
            <MissionMap />
          </Panel>
          <Panel style={{ height: '180px' } as React.CSSProperties}>
            <SystemHealth />
          </Panel>
        </div>
      </div>
    </div>
  )
}
