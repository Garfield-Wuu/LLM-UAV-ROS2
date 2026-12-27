import { useEffect } from 'react'
import { subscribeTopic } from '../lib/rosbridge'
import {
  TOPIC_LOCAL_POSITION,
  TOPIC_BATTERY,
  TOPIC_ATTITUDE,
} from '../lib/topicNames'
import { useTelemetryStore } from '../store/telemetryStore'

export function useTelemetry() {
  const setTelemetry = useTelemetryStore((s) => s.setTelemetry)

  useEffect(() => {
    const unsubPos = subscribeTopic<Record<string, number>>(
      TOPIC_LOCAL_POSITION,
      'px4_msgs/msg/VehicleLocalPosition',
      (msg) => {
        setTelemetry({
          x: msg.x ?? 0,
          y: msg.y ?? 0,
          z: msg.z ?? 0,
          altitude: -(msg.z ?? 0),
          vx: msg.vx ?? 0,
          vy: msg.vy ?? 0,
          vz: msg.vz ?? 0,
          timestamp: Date.now(),
        })
      },
    )

    const unsubBatt = subscribeTopic<Record<string, number>>(
      TOPIC_BATTERY,
      'px4_msgs/msg/BatteryStatus',
      (msg) => {
        setTelemetry({ battery: Math.round((msg.remaining ?? 1) * 100) })
      },
    )

    const unsubAtt = subscribeTopic<Record<string, number>>(
      TOPIC_ATTITUDE,
      'px4_msgs/msg/VehicleAttitude',
      (msg) => {
        // quaternion [w, x, y, z] → yaw in degrees
        const q = [msg.q0 ?? 1, msg.q1 ?? 0, msg.q2 ?? 0, msg.q3 ?? 0]
        const yaw = Math.atan2(
          2 * (q[0] * q[3] + q[1] * q[2]),
          1 - 2 * (q[2] ** 2 + q[3] ** 2),
        )
        setTelemetry({ heading: Math.round((yaw * 180) / Math.PI) })
      },
    )

    return () => {
      unsubPos()
      unsubBatt()
      unsubAtt()
    }
  }, [setTelemetry])
}
