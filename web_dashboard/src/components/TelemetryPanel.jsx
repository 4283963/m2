import React from 'react'
import {
  Battery,
  Signal,
  Thermometer,
  Activity,
  MapPin,
  Zap,
  AlertTriangle,
  CheckCircle,
  XCircle,
} from 'lucide-react'

const AGENT_COLORS = [
  { primary: '#00d4ff', bg: 'rgba(0, 212, 255, 0.1)' },
  { primary: '#22c55e', bg: 'rgba(34, 197, 94, 0.1)' },
  { primary: '#f97316', bg: 'rgba(249, 115, 22, 0.1)' },
  { primary: '#a855f7', bg: 'rgba(168, 85, 247, 0.1)' },
  { primary: '#ec4899', bg: 'rgba(236, 72, 153, 0.1)' },
]

function DroneCard({ name, battery, state, position, progress, color }) {
  const getBatteryColor = (bat) => {
    if (bat > 50) return 'text-green-500'
    if (bat > 20) return 'text-yellow-500'
    return 'text-red-500'
  }

  const getBatteryBg = (bat) => {
    if (bat > 50) return 'bg-green-500'
    if (bat > 20) return 'bg-yellow-500'
    return 'bg-red-500'
  }

  const getStateColor = (st) => {
    switch (st) {
      case 'FLYING':
        return 'text-green-500'
      case 'HOVER':
        return 'text-blue-400'
      case 'IDLE':
        return 'text-gray-400'
      case 'EMERGENCY':
        return 'text-orange-500'
      default:
        return 'text-gray-400'
    }
  }

  return (
    <div
      className="rounded-lg p-4 border"
      style={{
        backgroundColor: color.bg,
        borderColor: color.primary,
      }}
    >
      <div className="flex items-center justify-between mb-3">
        <span className="font-bold" style={{ color: color.primary }}>
          {name}
        </span>
        <div className="flex items-center gap-2">
          <div
            className={`w-2 h-2 rounded-full ${
              state === 'FLYING' ? 'animate-pulse bg-green-500' : 'bg-gray-500'
            }`}
          />
          <span className={`text-xs ${getStateColor(state)}`}>
            {state || 'IDLE'}
          </span>
        </div>
      </div>

      <div className="space-y-3">
        <div>
          <div className="flex items-center justify-between mb-1">
            <span className="text-xs text-gray-400">电量</span>
            <span className={`text-sm font-bold ${getBatteryColor(battery || 0)}`}>
              {(battery || 0).toFixed(1)}%
            </span>
          </div>
          <div className="w-full h-2 bg-gray-700 rounded-full overflow-hidden">
            <div
              className={`h-full transition-all duration-500 ${getBatteryBg(battery || 0)}`}
              style={{ width: `${battery || 0}%` }}
            />
          </div>
        </div>

        <div>
          <div className="flex items-center justify-between mb-1">
            <span className="text-xs text-gray-400">进度</span>
            <span className="text-sm text-white">
              {(progress?.progress || 0).toFixed(0)}%
            </span>
          </div>
          <div className="w-full h-2 bg-gray-700 rounded-full overflow-hidden">
            <div
              className="h-full transition-all duration-500"
              style={{
                width: `${progress?.progress || 0}%`,
                backgroundColor: color.primary,
              }}
            />
          </div>
          <div className="text-xs text-gray-500 mt-1">
            航点: {progress?.current || 0} / {progress?.total || 0}
          </div>
        </div>

        <div>
          <div className="text-xs text-gray-400 mb-1">位置</div>
          <div className="text-xs text-white font-mono">
            ({(position?.x || 0).toFixed(1)}, {(position?.y || 0).toFixed(1)}, {(position?.z || 0).toFixed(1)})
          </div>
        </div>
      </div>
    </div>
  )
}

export default function TelemetryPanel({
  agentNames = [],
  droneBatteries = {},
  droneStates = {},
  dronePositions = {},
  currentWaypointIndices = {},
  agentWaypoints = [],
  telemetry,
}) {
  const getProgress = (agentIdx, name) => {
    const total = agentWaypoints[agentIdx]?.length || 0
    const current = currentWaypointIndices[name] || 0
    return {
      current,
      total,
      progress: total > 0 ? (current / total) * 100 : 0,
    }
  }

  return (
    <div className="h-full flex flex-col">
      <div className="px-4 py-2 bg-warehouse-panel border-b border-warehouse-border">
        <div className="flex items-center justify-between">
          <div className="flex items-center gap-2">
            <Activity className="w-5 h-5 text-warehouse-accent" />
            <span className="text-white font-medium">实时遥测</span>
          </div>
          <span className="text-xs text-gray-400">
            {agentNames.length} 架无人机
          </span>
        </div>
      </div>

      <div className="flex-1 p-4 space-y-4 overflow-y-auto scrollbar-thin">
        {agentNames.map((name, idx) => (
          <DroneCard
            key={name}
            name={name}
            battery={droneBatteries[name]}
            state={droneStates[name]}
            position={dronePositions[name]}
            progress={getProgress(idx, name)}
            color={AGENT_COLORS[idx % AGENT_COLORS.length]}
          />
        ))}

        {telemetry && (
          <>
            <div className="bg-warehouse-panel rounded-lg p-4 border border-warehouse-border">
              <div className="flex items-center gap-2 mb-3">
                <Signal className="w-5 h-5 text-warehouse-accent" />
                <span className="text-gray-300">信号状态</span>
              </div>
              <div className="flex items-center justify-between">
                <span className="text-gray-400">信号强度</span>
                <span className="text-white">
                  {telemetry.signal_strength?.toFixed(0) || 0}%
                </span>
              </div>
              <div className="flex items-center justify-between mt-2">
                <span className="text-gray-400">GPS卫星</span>
                <span className="text-white">
                  {telemetry.satellites || 0} 颗
                </span>
              </div>
            </div>

            <div className="bg-warehouse-panel rounded-lg p-4 border border-warehouse-border">
              <div className="flex items-center gap-2 mb-3">
                <Thermometer className="w-5 h-5 text-warehouse-accent" />
                <span className="text-gray-300">温度监测</span>
              </div>
              <div className="flex items-center justify-between">
                <span className="text-gray-400">设备温度</span>
                <span className={`${
                  (telemetry.temperature || 0) > 50 ? 'text-red-500' : 'text-white'
                }`}>
                  {telemetry.temperature?.toFixed(1) || 0}°C
                </span>
              </div>
            </div>

            <div className="bg-warehouse-panel rounded-lg p-4 border border-warehouse-border">
              <div className="flex items-center gap-2 mb-3">
                <Zap className="w-5 h-5 text-warehouse-accent" />
                <span className="text-gray-300">电压电流</span>
              </div>
              <div className="grid grid-cols-2 gap-3">
                <div>
                  <div className="text-xs text-gray-500 mb-1">电压</div>
                  <div className="text-white font-mono">
                    {telemetry.battery_voltage?.toFixed(2) || 0}V
                  </div>
                </div>
                <div>
                  <div className="text-xs text-gray-500 mb-1">电流</div>
                  <div className="text-white font-mono">
                    {telemetry.battery_current?.toFixed(2) || 0}A
                  </div>
                </div>
              </div>
            </div>
          </>
        )}
      </div>
    </div>
  )
}
