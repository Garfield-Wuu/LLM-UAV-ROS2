import { create } from 'zustand'
import type { Telemetry } from '../types/telemetry'
import { DEFAULT_TELEMETRY } from '../types/telemetry'

interface TelemetryState {
  telemetry: Telemetry
  setTelemetry: (t: Partial<Telemetry>) => void
  positionHistory: [number, number][]   // [lat, lng] pairs for map trail
  homeGps: [number, number] | null
  setHomeGps: (gps: [number, number]) => void
}

export const useTelemetryStore = create<TelemetryState>((set) => ({
  telemetry: DEFAULT_TELEMETRY,
  setTelemetry: (t) =>
    set((s) => ({ telemetry: { ...s.telemetry, ...t } })),
  positionHistory: [],
  homeGps: null,
  setHomeGps: (gps) => set({ homeGps: gps }),
}))
