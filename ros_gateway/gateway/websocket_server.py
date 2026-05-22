"""
WebSocket Server - Streams real-time data to the frontend dashboard.

Provides live updates on:
- Multiple drone positions and trajectories
- Battery and telemetry
- Path planning status
- Warehouse state
- Emergency return commands
"""

import json
import time
import threading
from dataclasses import asdict
from typing import Dict, Any, List, Optional, Callable

try:
    import asyncio
    import websockets
    WEBSOCKET_AVAILABLE = True
except ImportError:
    WEBSOCKET_AVAILABLE = False
    print("[WARNING] websockets not available, using fallback HTTP server")

from .planner_client import Waypoint, Vec3
from .telemetry_subscriber import TelemetryData


class WebSocketServer:
    """Real-time WebSocket server for frontend data streaming."""

    def __init__(
        self,
        host: str = "0.0.0.0",
        port: int = 8765,
    ):
        self.host = host
        self.port = port
        self._clients: set = set()
        self._lock = threading.Lock()
        self._running: bool = False
        self._server_thread: Optional[threading.Thread] = None
        self._emergency_callbacks: Dict[str, Callable] = {}
        self._data_cache: Dict[str, Any] = {
            "drone_positions": {},
            "drone_batteries": {},
            "drone_states": {},
            "agent_waypoints": [],
            "agent_colors": [],
            "current_waypoint_indices": {},
            "warehouse_bounds": None,
            "obstacles": [],
            "planned_paths": [],
            "telemetry": {},
            "planning_status": "idle",
            "emergency_status": {},
        }

    def start(self) -> None:
        self._running = True
        self._server_thread = threading.Thread(target=self._run_server, daemon=True)
        self._server_thread.start()
        print(f"[WS] WebSocket server starting on ws://{self.host}:{self.port}")

    def stop(self) -> None:
        self._running = False
        if self._server_thread:
            self._server_thread.join(timeout=5)
        print("[WS] WebSocket server stopped")

    def register_emergency_callback(self, agent_id: str, callback: Callable) -> None:
        self._emergency_callbacks[agent_id] = callback

    def update_drone_position(self, agent_id: str, pos: Vec3) -> None:
        with self._lock:
            self._data_cache["drone_positions"][agent_id] = {
                "x": pos.x, "y": pos.y, "z": pos.z
            }

    def update_drone_battery(self, agent_id: str, battery: float) -> None:
        with self._lock:
            self._data_cache["drone_batteries"][agent_id] = battery

    def update_drone_state(self, agent_id: str, state: str) -> None:
        with self._lock:
            self._data_cache["drone_states"][agent_id] = state

    def update_waypoint_index(self, agent_id: str, index: int) -> None:
        with self._lock:
            self._data_cache["current_waypoint_indices"][agent_id] = index

    def set_agent_waypoints(self, agent_waypoints: List[List[Waypoint]], 
                            agent_colors: List[str], agent_names: List[str]) -> None:
        with self._lock:
            self._data_cache["agent_waypoints"] = [
                [{
                    "position": {"x": w.position.x, "y": w.position.y, "z": w.position.z},
                    "yaw": w.yaw,
                    "speed": w.speed,
                    "action": w.action
                } for w in wps] for wps in agent_waypoints
            ]
            self._data_cache["agent_colors"] = agent_colors
            self._data_cache["agent_names"] = agent_names
            for name in agent_names:
                if name not in self._data_cache["current_waypoint_indices"]:
                    self._data_cache["current_waypoint_indices"][name] = 0
                if name not in self._data_cache["drone_positions"]:
                    self._data_cache["drone_positions"][name] = {"x": 0, "y": 0, "z": 0}
                if name not in self._data_cache["drone_batteries"]:
                    self._data_cache["drone_batteries"][name] = 100.0
                if name not in self._data_cache["drone_states"]:
                    self._data_cache["drone_states"][name] = "IDLE"

    def set_obstacles(self, obstacles: list) -> None:
        with self._lock:
            self._data_cache["obstacles"] = obstacles

    def set_warehouse_bounds(self, bounds: Dict[str, Any]) -> None:
        with self._lock:
            self._data_cache["warehouse_bounds"] = bounds

    def set_planning_status(self, status: str) -> None:
        with self._lock:
            self._data_cache["planning_status"] = status

    def set_emergency_status(self, agent_id: str, status: str) -> None:
        with self._lock:
            self._data_cache["emergency_status"][agent_id] = status

    def _run_server(self) -> None:
        if not WEBSOCKET_AVAILABLE:
            print("[WS] WARNING: WebSocket server not available (install 'websockets' package)")
            return

        async def handler(websocket):
            self._clients.add(websocket)
            print(f"[WS] Client connected: {websocket.remote_address}")
            try:
                async for message in websocket:
                    try:
                        data = json.loads(message)
                        cmd = data.get("command")
                        if cmd == "emergency_return":
                            agent_id = data.get("agent_id", "")
                            print(f"[WS] Emergency return request for {agent_id}")
                            if agent_id in self._emergency_callbacks:
                                self._emergency_callbacks[agent_id]()
                                self.set_emergency_status(agent_id, "executing")
                            else:
                                print(f"[WS] No callback for {agent_id}")
                    except json.JSONDecodeError:
                        pass
            except websockets.exceptions.ConnectionClosed:
                pass
            finally:
                self._clients.remove(websocket)
                print(f"[WS] Client disconnected: {websocket.remote_address}")

        async def broadcast():
            while self._running:
                if self._clients:
                    with self._lock:
                        data = json.dumps(self._data_cache)
                    for client in list(self._clients):
                        try:
                            await client.send(data)
                        except:
                            pass
                await asyncio.sleep(0.05)

        async def main():
            async with websockets.serve(handler, self.host, self.port):
                await broadcast()

        loop = asyncio.new_event_loop()
        asyncio.set_event_loop(loop)
        try:
            loop.run_until_complete(main())
        except Exception as e:
            print(f"[WS] Server error: {e}")
        finally:
            loop.close()

    def get_status(self) -> Dict[str, Any]:
        with self._lock:
            return dict(self._data_cache)
