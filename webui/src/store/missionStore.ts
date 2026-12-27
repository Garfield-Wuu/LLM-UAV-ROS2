import { create } from 'zustand'
import type { ChatMessage, GuardrailEntry, StateMachineState, ValidatedPlan } from '../types/mission'

interface MissionState {
  chatHistory: ChatMessage[]
  addChat: (msg: ChatMessage) => void

  rawPlan: string
  setRawPlan: (v: string) => void

  validatedPlan: ValidatedPlan | null
  setValidatedPlan: (v: ValidatedPlan | null) => void

  guardrailLogs: GuardrailEntry[]
  addGuardrailLog: (e: GuardrailEntry) => void
  blockedCount: number

  stateMachine: StateMachineState
  setStateMachine: (s: StateMachineState) => void
}

export const useMissionStore = create<MissionState>((set) => ({
  chatHistory: [],
  addChat: (msg) =>
    set((s) => ({
      chatHistory: [...s.chatHistory.slice(-49), msg],
    })),

  rawPlan: '',
  setRawPlan: (v) => set({ rawPlan: v }),

  validatedPlan: null,
  setValidatedPlan: (v) => set({ validatedPlan: v }),

  guardrailLogs: [],
  addGuardrailLog: (e) =>
    set((s) => ({
      guardrailLogs: [...s.guardrailLogs.slice(-99), e],
      blockedCount: s.blockedCount + 1,
    })),
  blockedCount: 0,

  stateMachine: 'IDLE',
  setStateMachine: (s) => set({ stateMachine: s }),
}))
