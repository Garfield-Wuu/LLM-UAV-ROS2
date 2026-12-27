import { useEffect, useMemo, useState } from 'react'
import { MapContainer, TileLayer, Marker, Polyline, Popup, useMap } from 'react-leaflet'
import L from 'leaflet'
import 'leaflet/dist/leaflet.css'
import { useTelemetryStore } from '../../store/telemetryStore'

// Keep the simulation local unless the operator opts into external map tiles.
const useOsmTiles = import.meta.env.VITE_OSM_TILES === 'true'

const droneIcon = L.divIcon({
  className: '',
  html: '<div style="width:12px;height:12px;background:#00d26a;border:2px solid #fff;border-radius:50%;box-shadow:0 0 6px #00d26a"></div>',
  iconSize: [12, 12],
  iconAnchor: [6, 6],
})

// Default origin for NED → pseudo-GPS (simulator environment)
const ORIGIN_LAT = 47.641468
const ORIGIN_LNG = -122.140165

function nedToLatLng(x: number, y: number): [number, number] {
  const lat = ORIGIN_LAT + (x / 111320)
  const lng = ORIGIN_LNG + (y / (111320 * Math.cos((ORIGIN_LAT * Math.PI) / 180)))
  return [lat, lng]
}

function MapFollower({ pos }: { pos: [number, number] }) {
  const map = useMap()
  useEffect(() => {
    map.setView(pos, map.getZoom(), { animate: true })
  }, [pos, map])
  return null
}

export function MissionMap() {
  const telemetry = useTelemetryStore((s) => s.telemetry)
  const [trail, setTrail] = useState<[number, number][]>([[ORIGIN_LAT, ORIGIN_LNG]])

  const pos = useMemo(() => nedToLatLng(telemetry.x, telemetry.y), [telemetry.x, telemetry.y])

  useEffect(() => useTelemetryStore.subscribe(({ telemetry: next }) => {
    const point = nedToLatLng(next.x, next.y)
    setTrail((prev) => {
      const last = prev[prev.length - 1]
      if (!last || Math.abs(last[0] - point[0]) > 0.000001 || Math.abs(last[1] - point[1]) > 0.000001) {
        return [...prev.slice(-199), point]
      }
      return prev
    })
  }), [])

  return (
    <div className="flex flex-col h-full bg-[#0d1117]">
      <div className="px-3 py-2 border-b border-gray-800 shrink-0">
        <span className="text-[10px] font-semibold text-gray-400 tracking-widest uppercase">
          7. Mission Map &amp; Trajectory {useOsmTiles ? '' : '· Local NED'}
        </span>
      </div>
      <div className="flex-1 min-h-0">
        <MapContainer
          center={[ORIGIN_LAT, ORIGIN_LNG]}
          zoom={17}
          style={{ width: '100%', height: '100%' }}
          zoomControl={false}
          attributionControl={useOsmTiles}
        >
          {useOsmTiles && (
            <TileLayer
              url="https://tile.openstreetmap.org/{z}/{x}/{y}.png"
              attribution='&copy; <a href="https://www.openstreetmap.org/copyright">OpenStreetMap</a> contributors'
            />
          )}
          <MapFollower pos={pos} />
          {trail.length > 1 && (
            <Polyline positions={trail} color="#6b7280" weight={2} dashArray="4" />
          )}
          <Marker position={pos} icon={droneIcon}>
            <Popup>
              <span className="text-xs">
                UAV — Alt: {telemetry.altitude.toFixed(1)}m · Bat: {telemetry.battery}%
              </span>
            </Popup>
          </Marker>
        </MapContainer>
      </div>
    </div>
  )
}
