import { create } from 'zustand'
import type { SystemHealth } from '../types/health'
import { DEFAULT_HEALTH } from '../types/health'

interface HealthState {
  health: SystemHealth
  setHealth: (h: SystemHealth) => void
}

export const useHealthStore = create<HealthState>((set) => ({
  health: DEFAULT_HEALTH,
  setHealth: (h) => set({ health: h }),
}))
