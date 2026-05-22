import React from 'react'
import { Wifi, WifiOff, Activity } from 'lucide-react'
import { useWebSocket } from './hooks/useWebSocket'
import WarehouseMap from './components/WarehouseMap'
import TelemetryPanel from './components/TelemetryPanel'
import PathList from './components/PathList'
import ControlPanel from './components/ControlPanel'

export default function App() {
  const {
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
  } = useWebSocket()

  const handleStartPlanning = async () => {
    console.log('Starting multi-agent path planning...')
  }

  const handleExecute = () => {
    console.log('Executing multi-agent paths...')
  }

  const handleStop = () => {
    console.log('Stopping all executions...')
  }

  const handleEmergencyReturn = (agentId) => {
    console.log(`Emergency return for ${agentId}`)
    if (websocket && websocket.readyState === 1) {
      websocket.send(JSON.stringify({
        command: 'emergency_return',
        agent_id: agentId,
      }))
    }
  }

  return (
    <div className="h-screen w-screen bg-warehouse-bg text-white flex flex-col overflow-hidden">
      <header className="h-14 bg-warehouse-panel border-b border-warehouse-border flex items-center justify-between px-6">
        <div className="flex items-center gap-4">
          <div className="flex items-center gap-2">
            <Activity className="w-6 h-6 text-warehouse-accent" />
            <h1 className="text-lg font-bold text-white">
              仓储无人机路径规划系统 - 多机协同版
            </h1>
          </div>
          <span className="text-xs text-gray-500 px-2 py-1 bg-warehouse-bg rounded">
            v2.0.0
          </span>
        </div>

        <div className="flex items-center gap-6">
          <div className="flex items-center gap-4 text-sm">
            {agentNames.map((name, idx) => (
              <div key={name} className="flex items-center gap-2">
                <div
                  className="w-3 h-3 rounded-full"
                  style={{ backgroundColor: agentColors[idx]?.primary || '#00d4ff' }}
                />
                <span className="text-gray-300">{name}</span>
                <span className={droneStates[name] === 'FLYING' ? 'text-green-500' : 'text-gray-500'}>
                  {droneStates[name] === 'FLYING' ? '飞行中' : '待机'}
                </span>
              </div>
            ))}
          </div>
          <div className="flex items-center gap-2 text-sm">
            {connected ? (
              <>
                <Wifi className="w-4 h-4 text-green-500" />
                <span className="text-green-500">网关已连接</span>
              </>
            ) : (
              <>
                <WifiOff className="w-4 h-4 text-red-500" />
                <span className="text-red-500">网关未连接</span>
              </>
            )}
          </div>
          <div className="text-sm text-gray-400">
            {new Date().toLocaleString('zh-CN')}
          </div>
        </div>
      </header>

      <main className="flex-1 flex overflow-hidden">
        <aside className="w-72 border-r border-warehouse-border flex flex-col">
          <ControlPanel
            connected={connected}
            planningStatus={planningStatus}
            agentNames={agentNames}
            droneStates={droneStates}
            onStartPlanning={handleStartPlanning}
            onExecute={handleExecute}
            onStop={handleStop}
            onEmergencyReturn={handleEmergencyReturn}
            websocket={websocket}
          />
        </aside>

        <section className="flex-1 flex flex-col">
          <div className="flex-1 border-b border-warehouse-border">
            <WarehouseMap
              warehouseBounds={warehouseBounds}
              obstacles={obstacles}
              agentWaypoints={agentWaypoints}
              agentColors={agentColors}
              agentNames={agentNames}
              currentWaypointIndices={currentWaypointIndices}
              dronePositions={dronePositions}
              droneStates={droneStates}
            />
          </div>
        </section>

        <aside className="w-80 border-l border-warehouse-border flex flex-col">
          <div className="h-1/2 border-b border-warehouse-border">
            <TelemetryPanel
              agentNames={agentNames}
              droneBatteries={droneBatteries}
              droneStates={droneStates}
              dronePositions={dronePositions}
              currentWaypointIndices={currentWaypointIndices}
              agentWaypoints={agentWaypoints}
              telemetry={telemetry}
            />
          </div>
          <div className="flex-1">
            <PathList
              agentWaypoints={agentWaypoints}
              agentColors={agentColors}
              agentNames={agentNames}
              currentWaypointIndices={currentWaypointIndices}
            />
          </div>
        </aside>
      </main>

      <footer className="h-8 bg-warehouse-panel border-t border-warehouse-border flex items-center justify-between px-6 text-xs text-gray-500">
        <span>
          路径规划引擎: C++ (CBS + A*) | ROS网关: Python | 前端: React + Vite
        </span>
        <span>
          无人机: {agentNames.length} | 航点: {agentWaypoints.reduce((s, wps) => s + (wps?.length || 0), 0)}
        </span>
      </footer>
    </div>
  )
}
