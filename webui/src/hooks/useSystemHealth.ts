import { useEffect } from 'react'
import { subscribeTopic } from '../lib/rosbridge'
import { TOPIC_SYSTEM_HEALTH } from '../lib/topicNames'
import { useHealthStore } from '../store/healthStore'
import type { SystemHealth } from '../types/health'

export function useSystemHealth() {
  const setHealth = useHealthStore((s) => s.setHealth)

  useEffect(() => {
    const unsub = subscribeTopic<{ data: string }>(
      TOPIC_SYSTEM_HEALTH,
      'std_msgs/msg/String',
      (msg) => {
        try {
          setHealth(JSON.parse(msg.data) as SystemHealth)
        } catch {
          // keep previous health state on parse error
        }
      },
    )
    return unsub
  }, [setHealth])
}
