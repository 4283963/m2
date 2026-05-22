import { useState, useEffect, useCallback, useRef } from 'react'

const WS_URL = 'ws://localhost:8765'
const HTTP_URL = 'http://localhost:8765'

const DEFAULT_COLORS = [
  { primary: '#00d4ff', secondary: 'rgba(0, 212, 255, 0.3)', glow: 'rgba(0, 212, 255, 0.2)' },
  { primary: '#22c55e', secondary: 'rgba(34, 197, 94, 0.3)', glow: 'rgba(34, 197, 94, 0.2)' },
  { primary: '#f97316', secondary: 'rgba(249, 115, 22, 0.3)', glow: 'rgba(249, 115, 22, 0.2)' },
  { primary: '#a855f7', secondary: 'rgba(168, 85, 247, 0.3)', glow: 'rgba(168, 85, 247, 0.2)' },
  { primary: '#ec4899', secondary: 'rgba(236, 72, 153, 0.3)', glow: 'rgba(236, 72, 153, 0.2)' },
]

export function useWebSocket() {
  const [connected, setConnected] = useState(false)
  const [dronePositions, setDronePositions] = useState({})
  const [droneBatteries, setDroneBatteries] = useState({})
  const [droneStates, setDroneStates] = useState({})
  const [agentWaypoints, setAgentWaypoints] = useState([])
  const [agentColors, setAgentColors] = useState([])
  const [agentNames, setAgentNames] = useState([])
  const [currentWaypointIndices, setCurrentWaypointIndices] = useState({})
  const [warehouseBounds, setWarehouseBounds] = useState(null)
  const [obstacles, setObstacles] = useState([])
  const [telemetry, setTelemetry] = useState(null)
  const [planningStatus, setPlanningStatus] = useState('idle')
  const [websocket, setWebsocket] = useState(null)

  const wsRef = useRef(null)
  const reconnectTimeout = useRef(null)

  const processData = useCallback((data) => {
    if (data.drone_positions) {
      setDronePositions(data.drone_positions)
    }
    if (data.drone_batteries) {
      setDroneBatteries(data.drone_batteries)
    }
    if (data.drone_states) {
      setDroneStates(data.drone_states)
    }
    if (data.agent_waypoints) {
      setAgentWaypoints(data.agent_waypoints)
    }
    if (data.agent_colors) {
      setAgentColors(data.agent_colors)
    } else if (data.agent_names && data.agent_names.length > 0) {
      setAgentColors(data.agent_names.map((_, idx) => DEFAULT_COLORS[idx % DEFAULT_COLORS.length]))
    }
    if (data.agent_names) {
      setAgentNames(data.agent_names)
    }
    if (data.current_waypoint_indices) {
      setCurrentWaypointIndices(data.current_waypoint_indices)
    }
    if (data.warehouse_bounds) {
      setWarehouseBounds(data.warehouse_bounds)
    }
    if (data.obstacles) {
      setObstacles(data.obstacles)
    }
    if (data.telemetry) {
      setTelemetry(data.telemetry)
    }
    if (data.planning_status) {
      setPlanningStatus(data.planning_status)
    }
  }, [])

  const handleMessage = useCallback((event) => {
    try {
      const data = JSON.parse(event.data)
      processData(data)
    } catch (error) {
      console.error('WebSocket message parse error:', error)
    }
  }, [processData])

  const connect = useCallback(() => {
    try {
      const ws = new WebSocket(WS_URL)
      wsRef.current = ws
      setWebsocket(ws)

      ws.onopen = () => {
        setConnected(true)
        console.log('WebSocket connected')
      }

      ws.onmessage = handleMessage

      ws.onclose = () => {
        setConnected(false)
        console.log('WebSocket disconnected')
        reconnectTimeout.current = setTimeout(connect, 3000)
      }

      ws.onerror = (error) => {
        console.error('WebSocket error:', error)
        ws.close()
      }
    } catch (error) {
      console.error('WebSocket connection failed:', error)
      setConnected(false)
      reconnectTimeout.current = setTimeout(connect, 3000)
    }
  }, [handleMessage])

  useEffect(() => {
    connect()

    return () => {
      if (reconnectTimeout.current) {
        clearTimeout(reconnectTimeout.current)
      }
      if (wsRef.current) {
        wsRef.current.close()
      }
    }
  }, [connect])

  return {
    connected,
    dronePositions,
    droneBatteries,
    droneStates,
    agentWaypoints,
    agentColors,
    agentNames,
    currentWaypointIndices,
    warehouseBounds,
    obstacles,
    telemetry,
    planningStatus,
    websocket,
  }
}
