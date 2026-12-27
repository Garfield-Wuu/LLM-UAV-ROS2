import { Ros, Topic } from 'roslib'
import { ROSBRIDGE_URL } from './topicNames'

let ros: Ros | null = null
const listeners: ((connected: boolean) => void)[] = []

export function getRos(): Ros {
  if (!ros) {
    ros = new Ros({ url: ROSBRIDGE_URL })

    ros.on('connection', () => {
      console.log('[rosbridge] connected')
      listeners.forEach((fn) => fn(true))
    })
    ros.on('error', (_e: unknown) => {
      console.warn('[rosbridge] error', _e)
      listeners.forEach((fn) => fn(false))
    })
    ros.on('close', () => {
      console.warn('[rosbridge] closed — reconnecting in 3s')
      listeners.forEach((fn) => fn(false))
      setTimeout(() => {
        // Keep existing topic subscriptions on the same ROS client.
        ros?.connect(ROSBRIDGE_URL)
      }, 3000)
    })
  }
  return ros
}

export function onConnectionChange(fn: (connected: boolean) => void): () => void {
  listeners.push(fn)
  return () => {
    const idx = listeners.indexOf(fn)
    if (idx !== -1) listeners.splice(idx, 1)
  }
}

const publishers = new Map<string, Topic>()

function publish(topicName: string, messageType: string, data: string | boolean): boolean {
  // roslib queues messages until reconnection. Discard offline operator input.
  if (!ros?.isConnected) return false
  let topic = publishers.get(topicName)
  if (!topic) {
    topic = new Topic({ ros, name: topicName, messageType })
    publishers.set(topicName, topic)
  }
  topic.publish({ data })
  return true
}

export function publishString(topicName: string, data: string) {
  return publish(topicName, 'std_msgs/msg/String', data)
}

export function publishBool(topicName: string, data: boolean) {
  return publish(topicName, 'std_msgs/msg/Bool', data)
}

export function subscribeTopic<T>(
  topicName: string,
  messageType: string,
  callback: (msg: T) => void,
): () => void {
  const t = new Topic({
    ros: getRos(),
    name: topicName,
    messageType,
    throttle_rate: 100,
  })
  t.subscribe(callback as (msg: unknown) => void)
  return () => t.unsubscribe()
}
