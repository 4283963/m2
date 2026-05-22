import React, { useState } from 'react'
import {
  Play,
  Pause,
  Square,
  RefreshCw,
  Settings,
  Zap,
  MapPin,
  AlertTriangle,
  Home,
} from 'lucide-react'

export default function ControlPanel({
  connected,
  planningStatus,
  agentNames = [],
  droneStates = {},
  onStartPlanning,
  onExecute,
  onStop,
  onEmergencyReturn,
  websocket,
}) {
  const [isPlanning, setIsPlanning] = useState(false)
  const [isExecuting, setIsExecuting] = useState(false)
  const [selectedDrone, setSelectedDrone] = useState(null)
  const [emergencyStatus, setEmergencyStatus] = useState({})

  const handleStartPlanning = async () => {
    setIsPlanning(true)
    await onStartPlanning?.()
    setIsPlanning(false)
  }

  const handleExecute = () => {
    setIsExecuting(true)
    onExecute?.()
  }

  const handleStop = () => {
    setIsExecuting(false)
    onStop?.()
  }

  const handleEmergencyReturn = () => {
    if (!selectedDrone) return
    setEmergencyStatus(prev => ({ ...prev, [selectedDrone]: 'executing' }))
    onEmergencyReturn?.(selectedDrone)
    if (websocket) {
      websocket.send(JSON.stringify({
        command: 'emergency_return',
        agent_id: selectedDrone,
      }))
    }
  }

  const getStatusBadge = () => {
    if (!connected) {
      return (
        <div className="flex items-center gap-2 text-red-400">
          <div className="w-2 h-2 rounded-full bg-red-500" />
          <span className="text-xs">未连接</span>
        </div>
      )
    }

    switch (planningStatus) {
      case 'planning':
        return (
          <div className="flex items-center gap-2 text-yellow-400">
            <div className="w-2 h-2 rounded-full bg-yellow-500 animate-pulse" />
            <span className="text-xs">规划中</span>
          </div>
        )
      case 'success':
        return (
          <div className="flex items-center gap-2 text-green-400">
            <div className="w-2 h-2 rounded-full bg-green-500" />
            <span className="text-xs">规划完成</span>
          </div>
        )
      case 'failed':
        return (
          <div className="flex items-center gap-2 text-red-400">
            <div className="w-2 h-2 rounded-full bg-red-500" />
            <span className="text-xs">规划失败</span>
          </div>
        )
      default:
        return (
          <div className="flex items-center gap-2 text-warehouse-accent">
            <div className="w-2 h-2 rounded-full bg-warehouse-accent animate-pulse" />
            <span className="text-xs">已连接</span>
          </div>
        )
    }
  }

  return (
    <div className="h-full flex flex-col">
      <div className="px-4 py-2 bg-warehouse-panel border-b border-warehouse-border">
        <div className="flex items-center justify-between">
          <div className="flex items-center gap-2">
            <Settings className="w-5 h-5 text-warehouse-accent" />
            <span className="text-white font-medium">控制面板</span>
          </div>
          {getStatusBadge()}
        </div>
      </div>

      <div className="flex-1 p-4 space-y-4 overflow-y-auto">
        <div className="space-y-3">
          <h3 className="text-xs text-gray-500 uppercase tracking-wider">路径规划</h3>

          <div className="grid grid-cols-2 gap-2">
            <div className="bg-warehouse-panel rounded-lg p-3 border border-warehouse-border">
              <div className="flex items-center gap-2 mb-2">
                <MapPin className="w-4 h-4 text-green-500" />
                <span className="text-xs text-gray-400">无人机1</span>
              </div>
              <div className="text-xs text-white font-mono">
                (1.0, 1.0) → (28.0, 18.0)
              </div>
            </div>
            <div className="bg-warehouse-panel rounded-lg p-3 border border-warehouse-border">
              <div className="flex items-center gap-2 mb-2">
                <MapPin className="w-4 h-4 text-orange-500" />
                <span className="text-xs text-gray-400">无人机2</span>
              </div>
              <div className="text-xs text-white font-mono">
                (28.0, 1.0) → (1.0, 18.0)
              </div>
            </div>
          </div>

          <button
            onClick={handleStartPlanning}
            disabled={isPlanning || !connected}
            className={`w-full py-3 px-4 rounded-lg font-medium transition-all duration-300 flex items-center justify-center gap-2 ${
              isPlanning || !connected
                ? 'bg-gray-700 text-gray-500 cursor-not-allowed'
                : 'bg-warehouse-accent text-warehouse-bg hover:bg-warehouse-accent/80 active:scale-95'
            }`}
          >
            {isPlanning ? (
              <>
                <RefreshCw className="w-5 h-5 animate-spin" />
                <span>规划中...</span>
              </>
            ) : (
              <>
                <Zap className="w-5 h-5" />
                <span>开始规划</span>
              </>
            )}
          </button>
        </div>

        <div className="border-t border-warehouse-border pt-4 space-y-3">
          <h3 className="text-xs text-gray-500 uppercase tracking-wider">飞行控制</h3>

          <div className="grid grid-cols-2 gap-2">
            <button
              onClick={handleExecute}
              disabled={isExecuting || !connected}
              className={`py-3 px-4 rounded-lg font-medium transition-all duration-300 flex items-center justify-center gap-2 ${
                isExecuting || !connected
                  ? 'bg-gray-700 text-gray-500 cursor-not-allowed'
                  : 'bg-green-500 text-white hover:bg-green-600 active:scale-95'
              }`}
            >
              <Play className="w-5 h-5" />
              <span>执行</span>
            </button>

            <button
              onClick={handleStop}
              disabled={!connected}
              className={`py-3 px-4 rounded-lg font-medium transition-all duration-300 flex items-center justify-center gap-2 ${
                !connected
                  ? 'bg-gray-700 text-gray-500 cursor-not-allowed'
                  : 'bg-red-500 text-white hover:bg-red-600 active:scale-95'
              }`}
            >
              <Square className="w-5 h-5" />
              <span>停止</span>
            </button>
          </div>
        </div>

        <div className="border-t border-warehouse-border pt-4 space-y-3">
          <h3 className="text-xs text-gray-500 uppercase tracking-wider flex items-center gap-2">
            <AlertTriangle className="w-3 h-3 text-orange-500" />
            紧急返航
          </h3>

          <div className="space-y-2">
            <label className="text-xs text-gray-400">选择无人机</label>
            <select
              value={selectedDrone || ''}
              onChange={(e) => setSelectedDrone(e.target.value)}
              className="w-full bg-warehouse-panel border border-warehouse-border rounded-lg px-3 py-2 text-white text-sm focus:outline-none focus:border-warehouse-accent"
            >
              <option value="">-- 选择无人机 --</option>
              {agentNames.map((name, idx) => (
                <option key={name} value={name}>
                  {name} - {droneStates[name] === 'FLYING' ? '飞行中' : '待机'}
                </option>
              ))}
            </select>
          </div>

          <button
            onClick={handleEmergencyReturn}
            disabled={!selectedDrone || !connected}
            className={`w-full py-3 px-4 rounded-lg font-medium transition-all duration-300 flex items-center justify-center gap-2 ${
              !selectedDrone || !connected
                ? 'bg-gray-700 text-gray-500 cursor-not-allowed'
                : 'bg-orange-500 text-white hover:bg-orange-600 active:scale-95 animate-pulse'
            }`}
          >
            <Home className="w-5 h-5" />
            <span>紧急返航</span>
          </button>

          {emergencyStatus[selectedDrone] && (
            <div className="bg-orange-500/20 border border-orange-500 rounded-lg p-2 text-center">
              <span className="text-xs text-orange-400">
                {selectedDrone} 正在返航...
              </span>
            </div>
          )}
        </div>

        <div className="border-t border-warehouse-border pt-4">
          <h3 className="text-xs text-gray-500 uppercase tracking-wider mb-3">系统信息</h3>
          <div className="space-y-2 text-sm">
            <div className="flex justify-between">
              <span className="text-gray-500">连接状态</span>
              <span className={connected ? 'text-green-500' : 'text-red-500'}>
                {connected ? '已连接' : '已断开'}
              </span>
            </div>
            <div className="flex justify-between">
              <span className="text-gray-500">规划算法</span>
              <span className="text-white">CBS + A*</span>
            </div>
            <div className="flex justify-between">
              <span className="text-gray-500">无人机数量</span>
              <span className="text-white">{agentNames.length}</span>
            </div>
            <div className="flex justify-between">
              <span className="text-gray-500">安全距离</span>
              <span className="text-white">1.5 m</span>
            </div>
            <div className="flex justify-between">
              <span className="text-gray-500">栅格分辨率</span>
              <span className="text-white">0.1 m</span>
            </div>
          </div>
        </div>
      </div>
    </div>
  )
}
