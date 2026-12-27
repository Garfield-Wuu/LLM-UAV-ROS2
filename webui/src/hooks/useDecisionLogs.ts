import { useEffect } from 'react'
import { subscribeTopic } from '../lib/rosbridge'
import {
  TOPIC_LLM_RAW_PLAN,
  TOPIC_VALIDATED_PLAN,
  TOPIC_GUARDRAIL_LOG,
} from '../lib/topicNames'
import { useMissionStore } from '../store/missionStore'
import type { GuardrailEntry } from '../types/mission'

export function useDecisionLogs() {
  const setRawPlan = useMissionStore((s) => s.setRawPlan)
  const setValidatedPlan = useMissionStore((s) => s.setValidatedPlan)
  const addGuardrailLog = useMissionStore((s) => s.addGuardrailLog)

  useEffect(() => {
    const unsubRaw = subscribeTopic<{ data: string }>(
      TOPIC_LLM_RAW_PLAN,
      'std_msgs/msg/String',
      (msg) => setRawPlan(msg.data),
    )

    const unsubVal = subscribeTopic<{ data: string }>(
      TOPIC_VALIDATED_PLAN,
      'std_msgs/msg/String',
      (msg) => {
        try {
          setValidatedPlan(JSON.parse(msg.data))
        } catch {
          setValidatedPlan({ raw: msg.data })
        }
      },
    )

    const unsubGuard = subscribeTopic<{ data: string }>(
      TOPIC_GUARDRAIL_LOG,
      'std_msgs/msg/String',
      (msg) => {
        const entry: GuardrailEntry = {
          id: crypto.randomUUID(),
          timestamp: Date.now(),
          reason: msg.data,
        }
        addGuardrailLog(entry)
      },
    )

    return () => {
      unsubRaw()
      unsubVal()
      unsubGuard()
    }
  }, [setRawPlan, setValidatedPlan, addGuardrailLog])
}
