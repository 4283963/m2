import React, { useMemo } from 'react'
import { Map as MapIcon, Box, Navigation } from 'lucide-react'

const AGENT_COLORS = [
  { primary: '#00d4ff', secondary: 'rgba(0, 212, 255, 0.3)', glow: 'rgba(0, 212, 255, 0.2)' },
  { primary: '#22c55e', secondary: 'rgba(34, 197, 94, 0.3)', glow: 'rgba(34, 197, 94, 0.2)' },
  { primary: '#f97316', secondary: 'rgba(249, 115, 22, 0.3)', glow: 'rgba(249, 115, 22, 0.2)' },
  { primary: '#a855f7', secondary: 'rgba(168, 85, 247, 0.3)', glow: 'rgba(168, 85, 247, 0.2)' },
  { primary: '#ec4899', secondary: 'rgba(236, 72, 153, 0.3)', glow: 'rgba(236, 72, 153, 0.2)' },
]

export default function WarehouseMap({
  warehouseBounds,
  obstacles,
  agentWaypoints = [],
  agentColors = [],
  agentNames = [],
  currentWaypointIndices = {},
  dronePositions = {},
  droneStates = {},
}) {
  const { scaleX, scaleY, offsetX, offsetY } = useMemo(() => {
    if (!warehouseBounds) {
      return { scaleX: 1, scaleY: 1, offsetX: 0, offsetY: 0, gridSize: 50 }
    }

    const width = warehouseBounds.max?.x || 30
    const height = warehouseBounds.max?.y || 20
    const padding = 40
    const svgWidth = 800 - padding * 2
    const svgHeight = 600 - padding * 2

    const sX = svgWidth / width
    const sY = svgHeight / height
    const scale = Math.min(sX, sY)
    const offX = padding + (svgWidth - width * scale) / 2
    const offY = padding + (svgHeight - height * scale) / 2

    return { scaleX: scale, scaleY: scale, offsetX: offX, offsetY: offY, gridSize: 50 }
  }, [warehouseBounds])

  const worldToScreen = (x, y) => ({
    x: offsetX + x * scaleX,
    y: offsetY + y * scaleY,
  })

  const gridLines = useMemo(() => {
    if (!warehouseBounds) return []
    const lines = []
    const step = 1

    for (let x = 0; x <= (warehouseBounds.max?.x || 30); x += step) {
      const start = worldToScreen(x, 0)
      const end = worldToScreen(x, warehouseBounds.max?.y || 20)
      lines.push(
        <line
          key={`v-${x}`}
          x1={start.x}
          y1={start.y}
          x2={end.x}
          y2={end.y}
          className="grid-line"
        />
      )
    }

    for (let y = 0; y <= (warehouseBounds.max?.y || 20); y += step) {
      const start = worldToScreen(0, y)
      const end = worldToScreen(warehouseBounds.max?.x || 30, y)
      lines.push(
        <line
          key={`h-${y}`}
          x1={start.x}
          y1={start.y}
          x2={end.x}
          y2={end.y}
          className="grid-line"
        />
      )
    }

    return lines
  }, [warehouseBounds, scaleX, scaleY, offsetX, offsetY])

  const shelfRects = useMemo(() => {
    return obstacles.map((obs, idx) => {
      const topLeft = worldToScreen(obs.min?.x || 0, obs.min?.y || 0)
      const bottomRight = worldToScreen(obs.max?.x || 0, obs.max?.y || 0)
      const width = bottomRight.x - topLeft.x
      const height = bottomRight.y - topLeft.y

      return (
        <g key={obs.id || idx}>
          <rect
            className="shelf-cell"
            x={topLeft.x}
            y={topLeft.y}
            width={width}
            height={height}
            fill="rgba(100, 116, 139, 0.5)"
            stroke="#475569"
            strokeWidth={1.5}
            rx={4}
          />
          <text
            x={topLeft.x + width / 2}
            y={topLeft.y + height / 2}
            fill="#94a3b8"
            fontSize="10"
            textAnchor="middle"
            dominantBaseline="middle"
          >
            {obs.id?.split('_').slice(1).join('-') || idx}
          </text>
        </g>
      )
    })
  }, [obstacles, scaleX, scaleY, offsetX, offsetY])

  const pathLines = useMemo(() => {
    return agentWaypoints.map((waypoints, agentIdx) => {
      if (!waypoints || waypoints.length < 2) return null

      const color = agentColors[agentIdx] || AGENT_COLORS[agentIdx % AGENT_COLORS.length]
      const currentIdx = currentWaypointIndices[agentNames[agentIdx]] || 0

      const points = waypoints.map((wp) => {
        const x = wp.position?.x || wp.x || 0
        const y = wp.position?.y || wp.y || 0
        return worldToScreen(x, y)
      })

      const pathData = points
        .map((p, i) => (i === 0 ? `M ${p.x} ${p.y}` : `L ${p.x} ${p.y}`))
        .join(' ')

      const completedData = points
        .slice(0, currentIdx + 1)
        .map((p, i) => (i === 0 ? `M ${p.x} ${p.y}` : `L ${p.x} ${p.y}`))
        .join(' ')

      return (
        <g key={`path-${agentIdx}`}>
          <path
            d={pathData}
            fill="none"
            stroke={color.secondary}
            strokeWidth={2}
            className="path-line"
          />
          <path
            d={completedData}
            fill="none"
            stroke={color.primary}
            strokeWidth={2.5}
          />
        </g>
      )
    })
  }, [agentWaypoints, agentColors, agentNames, currentWaypointIndices, scaleX, scaleY, offsetX, offsetY])

  const waypointMarkers = useMemo(() => {
    return agentWaypoints.map((waypoints, agentIdx) => {
      if (!waypoints) return null
      const color = agentColors[agentIdx] || AGENT_COLORS[agentIdx % AGENT_COLORS.length]
      const currentIdx = currentWaypointIndices[agentNames[agentIdx]] || 0

      return waypoints.map((wp, idx) => {
        const x = wp.position?.x || wp.x || 0
        const y = wp.position?.y || wp.y || 0
        const pos = worldToScreen(x, y)
        const isCurrent = idx === currentIdx
        const isPassed = idx < currentIdx

        return (
          <g key={`wp-${agentIdx}-${idx}`}>
            <circle
              cx={pos.x}
              cy={pos.y}
              r={isCurrent ? 8 : 5}
              fill={isPassed ? color.primary : isCurrent ? color.primary : '#64748b'}
              stroke={isCurrent ? '#fff' : 'none'}
              strokeWidth={2}
              opacity={isPassed ? 0.6 : 1}
            >
              {isCurrent && (
                <animate
                  attributeName="r"
                  values="8;12;8"
                  dur="1s"
                  repeatCount="indefinite"
                />
              )}
            </circle>
          </g>
        )
      })
    })
  }, [agentWaypoints, agentColors, agentNames, currentWaypointIndices, scaleX, scaleY, offsetX, offsetY])

  const droneMarkers = useMemo(() => {
    return agentNames.map((name, agentIdx) => {
      const pos = dronePositions[name]
      if (!pos) return null

      const screenPos = worldToScreen(pos.x || 0, pos.y || 0)
      const color = agentColors[agentIdx] || AGENT_COLORS[agentIdx % AGENT_COLORS.length]
      const state = droneStates[name]
      const isFlying = state === 'FLYING'

      return (
        <g key={`drone-${name}`} transform={`translate(${screenPos.x}, ${screenPos.y})`}>
          <circle r={15} fill={color.glow}>
            {isFlying && (
              <animate
                attributeName="r"
                values="15;25;15"
                dur="2s"
                repeatCount="indefinite"
              />
            )}
          </circle>
          <polygon
            points="0,-10 8,8 0,4 -8,8"
            fill={color.primary}
            stroke="#fff"
            strokeWidth={1}
            className="drone-icon"
          />
          <circle r={3} fill="#fff" />
          <text
            y={-18}
            fill={color.primary}
            fontSize="11"
            textAnchor="middle"
            fontWeight="bold"
          >
            {name}
          </text>
        </g>
      )
    })
  }, [agentNames, agentColors, dronePositions, droneStates, scaleX, scaleY, offsetX, offsetY])

  const legends = useMemo(() => {
    return agentNames.map((name, agentIdx) => {
      const color = agentColors[agentIdx] || AGENT_COLORS[agentIdx % AGENT_COLORS.length]
      return (
        <div key={`legend-${name}`} className="flex items-center gap-1">
          <div className="w-3 h-3 rounded-full" style={{ backgroundColor: color.primary }} />
          <span>{name}</span>
        </div>
      )
    })
  }, [agentNames, agentColors])

  const firstDronePos = dronePositions[agentNames[0]] || null

  return (
    <div className="h-full flex flex-col">
      <div className="flex items-center justify-between px-4 py-2 bg-warehouse-panel border-b border-warehouse-border">
        <div className="flex items-center gap-2">
          <MapIcon className="w-5 h-5 text-warehouse-accent" />
          <span className="text-white font-medium">仓库平面图</span>
        </div>
        <div className="flex items-center gap-4 text-xs text-gray-400">
          {legends}
        </div>
      </div>
      <div className="flex-1 relative overflow-hidden">
        <svg
          viewBox="0 0 800 600"
          className="w-full h-full"
          preserveAspectRatio="xMidYMid meet"
        >
          <rect
            x={0}
            y={0}
            width={800}
            height={600}
            fill="#0a0e17"
          />

          <rect
            x={offsetX - 5}
            y={offsetY - 5}
            width={(warehouseBounds?.max?.x || 30) * scaleX + 10}
            height={(warehouseBounds?.max?.y || 20) * scaleY + 10}
            fill="none"
            stroke="#1e293b"
            strokeWidth={3}
            rx={8}
          />

          {gridLines}
          {shelfRects}
          {pathLines}
          {waypointMarkers}
          {droneMarkers}

          <text
            x={offsetX}
            y={offsetY - 15}
            fill="#64748b"
            fontSize="12"
          >
            (0, 0)
          </text>
          <text
            x={offsetX + (warehouseBounds?.max?.x || 30) * scaleX}
            y={offsetY - 15}
            fill="#64748b"
            fontSize="12"
            textAnchor="end"
          >
            ({warehouseBounds?.max?.x || 30}, 0)
          </text>
          <text
            x={offsetX}
            y={offsetY + (warehouseBounds?.max?.y || 20) * scaleY + 20}
            fill="#64748b"
            fontSize="12"
          >
            (0, {warehouseBounds?.max?.y || 20})
          </text>
        </svg>

        <div className="absolute bottom-4 left-4 bg-warehouse-panel/90 border border-warehouse-border rounded-lg px-4 py-2">
          <div className="flex items-center gap-2 text-sm">
            <Navigation className="w-4 h-4 text-warehouse-accent" />
            <span className="text-gray-400">坐标:</span>
            <span className="text-white font-mono">
              ({(firstDronePos?.x || 0).toFixed(2)}, {(firstDronePos?.y || 0).toFixed(2)}, {(firstDronePos?.z || 0).toFixed(2)})
            </span>
          </div>
        </div>

        <div className="absolute top-4 right-4 bg-warehouse-panel/90 border border-warehouse-border rounded-lg px-3 py-2">
          <div className="flex items-center gap-2 text-xs">
            <Box className="w-3 h-3 text-gray-400" />
            <span className="text-gray-400">货架:</span>
            <span className="text-white">{obstacles.length}</span>
          </div>
        </div>

        <div className="absolute top-4 left-4 bg-warehouse-panel/90 border border-warehouse-border rounded-lg px-3 py-2">
          <div className="flex items-center gap-2 text-xs">
            <span className="text-gray-400">无人机:</span>
            <span className="text-white">{agentNames.length}</span>
          </div>
        </div>
      </div>
    </div>
  )
}
