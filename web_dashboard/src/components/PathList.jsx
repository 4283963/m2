import React, { useState } from 'react'
import { List, MapPin, CheckCircle, Circle, ChevronDown, ChevronRight } from 'lucide-react'

const AGENT_COLORS = [
  { primary: '#00d4ff', bg: 'rgba(0, 212, 255, 0.1)' },
  { primary: '#22c55e', bg: 'rgba(34, 197, 94, 0.1)' },
  { primary: '#f97316', bg: 'rgba(249, 115, 22, 0.1)' },
  { primary: '#a855f7', bg: 'rgba(168, 85, 247, 0.1)' },
  { primary: '#ec4899', bg: 'rgba(236, 72, 153, 0.1)' },
]

function WaypointItem({ wp, idx, currentIdx, color }) {
  const isCurrent = idx === currentIdx
  const isPassed = idx < currentIdx

  const getWaypointAction = (action) => {
    switch (action) {
      case 'inspect':
        return <span className="px-2 py-0.5 bg-blue-500/20 text-blue-400 text-xs rounded">盘点</span>
      case 'hover':
        return <span className="px-2 py-0.5 bg-gray-500/20 text-gray-400 text-xs rounded">悬停</span>
      case 'emergency_return':
        return <span className="px-2 py-0.5 bg-orange-500/20 text-orange-400 text-xs rounded">返航</span>
      default:
        return <span className="px-2 py-0.5 bg-gray-500/20 text-gray-400 text-xs rounded">巡航</span>
    }
  }

  return (
    <div
      className={`px-4 py-3 transition-all duration-300 ${
        isCurrent
          ? 'border-l-2'
          : isPassed
          ? ''
          : 'hover:bg-warehouse-panel/50'
      }`}
      style={{
        backgroundColor: isCurrent ? color.bg : isPassed ? 'rgba(34, 197, 94, 0.05)' : undefined,
        borderLeftColor: isCurrent ? color.primary : undefined,
      }}
    >
      <div className="flex items-center justify-between">
        <div className="flex items-center gap-3">
          {isPassed ? (
            <CheckCircle className="w-4 h-4 text-green-500" />
          ) : isCurrent ? (
            <MapPin className="w-4 h-4 animate-pulse" style={{ color: color.primary }} />
          ) : (
            <Circle className="w-4 h-4 text-gray-500" />
          )}
          <span className={`font-mono text-sm ${
            isCurrent ? '' :
            isPassed ? 'text-green-500' : 'text-gray-300'
          }`} style={{ color: isCurrent ? color.primary : undefined }}>
            #{idx.toString().padStart(3, '0')}
          </span>
        </div>
        {getWaypointAction(wp.action)}
      </div>

      <div className="mt-2 grid grid-cols-3 gap-2 text-xs">
        <div>
          <span className="text-gray-500">X: </span>
          <span className="text-gray-300 font-mono">
            {(wp.position?.x || wp.x || 0).toFixed(2)}
          </span>
        </div>
        <div>
          <span className="text-gray-500">Y: </span>
          <span className="text-gray-300 font-mono">
            {(wp.position?.y || wp.y || 0).toFixed(2)}
          </span>
        </div>
        <div>
          <span className="text-gray-500">Z: </span>
          <span className="text-gray-300 font-mono">
            {(wp.position?.z || wp.z || 0).toFixed(2)}
          </span>
        </div>
      </div>

      <div className="mt-1 flex items-center gap-4 text-xs text-gray-500">
        <span>速度: {wp.speed?.toFixed(1) || 0} m/s</span>
      </div>
    </div>
  )
}

function AgentSection({ name, waypoints, currentIdx, color, isDefaultOpen }) {
  const [isOpen, setIsOpen] = useState(isDefaultOpen)

  return (
    <div className="border-b border-warehouse-border">
      <button
        onClick={() => setIsOpen(!isOpen)}
        className="w-full px-4 py-2 flex items-center justify-between hover:bg-warehouse-panel/50 transition-colors"
      >
        <div className="flex items-center gap-2">
          <div
            className="w-3 h-3 rounded-full"
            style={{ backgroundColor: color.primary }}
          />
          <span className="font-medium" style={{ color: color.primary }}>
            {name}
          </span>
          <span className="text-xs text-gray-500">
            {waypoints?.length || 0} 航点
          </span>
        </div>
        {isOpen ? (
          <ChevronDown className="w-4 h-4 text-gray-500" />
        ) : (
          <ChevronRight className="w-4 h-4 text-gray-500" />
        )}
      </button>

      {isOpen && (
        <div className="divide-y divide-warehouse-border">
          {waypoints?.map((wp, idx) => (
            <WaypointItem
              key={idx}
              wp={wp}
              idx={idx}
              currentIdx={currentIdx}
              color={color}
            />
          ))}
        </div>
      )}
    </div>
  )
}

export default function PathList({
  agentWaypoints = [],
  agentColors = [],
  agentNames = [],
  currentWaypointIndices = {},
}) {
  const totalWaypoints = agentWaypoints.reduce((sum, wps) => sum + (wps?.length || 0), 0)

  return (
    <div className="h-full flex flex-col">
      <div className="px-4 py-2 bg-warehouse-panel border-b border-warehouse-border">
        <div className="flex items-center justify-between">
          <div className="flex items-center gap-2">
            <List className="w-5 h-5 text-warehouse-accent" />
            <span className="text-white font-medium">航点列表</span>
          </div>
          <span className="text-xs text-gray-400">
            {totalWaypoints} 个航点
          </span>
        </div>
      </div>

      <div className="flex-1 overflow-y-auto scrollbar-thin">
        {totalWaypoints === 0 ? (
          <div className="h-full flex items-center justify-center">
            <div className="text-center text-gray-500">
              <List className="w-12 h-12 mx-auto mb-2 opacity-50" />
              <p>暂无航点数据</p>
              <p className="text-xs mt-1">等待路径规划完成...</p>
            </div>
          </div>
        ) : (
          agentNames.map((name, idx) => (
            <AgentSection
              key={name}
              name={name}
              waypoints={agentWaypoints[idx]}
              currentIdx={currentWaypointIndices[name] || 0}
              color={agentColors[idx] || AGENT_COLORS[idx % AGENT_COLORS.length]}
              isDefaultOpen={idx === 0}
            />
          ))
        )}
      </div>
    </div>
  )
}
