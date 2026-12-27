export interface Telemetry {
  altitude: number       // meters, NED Z (negated for display)
  vx: number             // m/s
  vy: number
  vz: number
  x: number              // NED position meters
  y: number
  z: number
  heading: number        // degrees
  battery: number        // percent 0-100
  timestamp: number
}

export const DEFAULT_TELEMETRY: Telemetry = {
  altitude: 0,
  vx: 0, vy: 0, vz: 0,
  x: 0, y: 0, z: 0,
  heading: 0,
  battery: 100,
  timestamp: 0,
}
