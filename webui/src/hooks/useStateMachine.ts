import { useEffect } from 'react'
import { subscribeTopic } from '../lib/rosbridge'
import { TOPIC_STATE_MACHINE } from '../lib/topicNames'
import { useMissionStore } from '../store/missionStore'
import type { StateMachineState } from '../types/mission'

export function useStateMachine() {
  const setStateMachine = useMissionStore((s) => s.setStateMachine)

  useEffect(() => {
    const unsub = subscribeTopic<{ data: string }>(
      TOPIC_STATE_MACHINE,
      'std_msgs/msg/String',
      (msg) => {
        setStateMachine(msg.data.toUpperCase() as StateMachineState)
      },
    )
    return unsub
  }, [setStateMachine])
}
