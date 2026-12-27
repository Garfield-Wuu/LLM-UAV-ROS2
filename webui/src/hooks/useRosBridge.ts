import { useEffect } from 'react'
import { getRos, onConnectionChange } from '../lib/rosbridge'
import { useConnectionStore } from '../store/connectionStore'

export function useRosBridge() {
  const setConnected = useConnectionStore((s) => s.setConnected)

  useEffect(() => {
    getRos() // trigger connection
    const unsub = onConnectionChange(setConnected)
    return unsub
  }, [setConnected])
}
