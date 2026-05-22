"""
Main Gateway Entry Point - Orchestrates all gateway components.

Integrates the planner client, ROS publisher, telemetry subscriber,
and WebSocket server into a cohesive system.
"""

import json
import time
import signal
import argparse
import threading
from dataclasses import asdict
from typing import List, Optional, Tuple

from .planner_client import (
    PlannerClient,
    Vec3,
    Waypoint,
    Obstacle,
    BoundingBox,
    PlanningResult,
    MultiAgentResult,
)
from .ros_publisher import ROSPublisher, DroneState, MultiDroneManager
from .telemetry_subscriber import TelemetrySubscriber
from .websocket_server import WebSocketServer


class DroneGateway:
    """Main gateway orchestrator connecting all components."""

    def __init__(
        self,
        planner_type: str = "astar",
        resolution: float = 0.1,
        margin: float = 0.15,
        safety_distance: float = 1.5,
        ws_host: str = "0.0.0.0",
        ws_port: int = 8765,
        ros_node_name: str = "drone_path_gateway",
        num_drones: int = 2,
    ):
        self._planner = PlannerClient(
            planner_type=planner_type,
            resolution=resolution,
            margin=margin,
            safety_distance=safety_distance,
        )
        self._ros_pub = ROSPublisher(node_name=ros_node_name)
        self._telemetry = TelemetrySubscriber(max_history=2000, update_rate=10.0)
        self._ws_server = WebSocketServer(host=ws_host, port=ws_port)
        self._drone_manager = MultiDroneManager(num_drones=num_drones)

        self._running: bool = False
        self._current_plan: Optional[PlanningResult] = None
        self._current_multi_plan: Optional[MultiAgentResult] = None
        self._home_position = Vec3(1.0, 1.0, 2.0)

        self._setup_callbacks()

    def _setup_callbacks(self) -> None:
        self._ros_pub.on_state_update(self._handle_drone_state)
        self._telemetry.on_update(self._handle_telemetry)

        for drone in self._drone_manager.get_all_drones():
            agent_id = drone["id"]
            self._ws_server.register_emergency_callback(
                agent_id,
                lambda aid=agent_id: self._handle_emergency_return(aid)
            )

    def _handle_drone_state(self, state: DroneState) -> None:
        self._telemetry.update_from_drone_state(state)
        self._ws_server.update_drone_position("drone_0", state.position)
        self._ws_server.update_drone_battery("drone_0", state.battery)

    def _handle_telemetry(self, telemetry) -> None:
        pass

    def _handle_emergency_return(self, agent_id: str) -> None:
        print(f"[EMERGENCY] Processing emergency return for {agent_id}")

        state = self._drone_manager.get_state(agent_id)
        if state is None:
            print(f"[EMERGENCY] Agent {agent_id} not found")
            return

        current_pos = Vec3(
            x=state.position.x,
            y=state.position.y,
            z=state.position.z,
        )

        home_wps = self._planner.emergency_return(current_pos, self._home_position)

        if home_wps:
            self._drone_manager.emergency_return(agent_id, home_wps)
            print(f"[EMERGENCY] {agent_id} returning home, {len(home_wps)} waypoints")
        else:
            print(f"[EMERGENCY] Failed to plan emergency return path for {agent_id}")

    def _update_drone_states_to_ws(self) -> None:
        for drone in self._drone_manager.get_all_drones():
            agent_id = drone["id"]
            state = drone["state"]
            self._ws_server.update_drone_position(
                agent_id,
                Vec3(x=state.position.x, y=state.position.y, z=state.position.z)
            )
            self._ws_server.update_drone_battery(agent_id, state.battery)
            self._ws_server.update_drone_state(
                agent_id,
                "FLYING" if drone["running"] else "IDLE"
            )
            self._ws_server.update_waypoint_index(agent_id, drone["current_index"])

    def _start_state_updater(self) -> None:
        def updater():
            while self._running:
                self._update_drone_states_to_ws()
                time.sleep(0.1)

        thread = threading.Thread(target=updater, daemon=True)
        thread.start()

    def configure_warehouse(
        self,
        length: float,
        width: float,
        height: float,
        num_rows: int = 5,
        num_cols: int = 6,
        shelf_height: float = 3.0,
        shelf_width: float = 1.5,
        aisle_width: float = 1.5,
    ) -> List[Obstacle]:
        bounds = BoundingBox(
            min=Vec3(0.0, 0.0, 0.0),
            max=Vec3(length, width, height),
        )
        self._planner.set_bounds(bounds)

        shelves = self._planner.generate_shelf_obstacles(
            length, width, height,
            num_rows, num_cols,
            shelf_height, shelf_width, aisle_width,
        )
        self._planner.load_obstacles(shelves)

        self._ws_server.set_warehouse_bounds(asdict(bounds))
        self._ws_server.set_obstacles([asdict(s) for s in shelves])

        print(f"[CONFIG] Warehouse: {length}x{width}x{height}m")
        print(f"[CONFIG] Generated {len(shelves)} shelves ({num_rows}x{num_cols})")

        return shelves

    def plan_path(
        self,
        start: Vec3,
        goal: Vec3,
        max_iterations: int = 200000,
        heuristic_weight: float = 1.2,
    ) -> PlanningResult:
        self._ws_server.set_planning_status("planning")

        result = self._planner.plan(
            start, goal, max_iterations, heuristic_weight
        )

        if result.success:
            self._current_plan = result
            self._ws_server.set_agent_waypoints(
                [result.waypoints],
                [self._planner.get_agent_color(0)],
                ["drone_0"]
            )
            self._ws_server.set_planning_status("success")
            print(f"[PLAN] Success: {len(result.waypoints)} waypoints, "
                  f"{result.total_distance:.2f}m, {result.total_time:.1f}s")
        else:
            self._ws_server.set_planning_status("failed")
            print(f"[PLAN] Failed: {result.message}")

        return result

    def plan_multi_agent(
        self,
        agent_tasks: List[Tuple[Vec3, Vec3]],
        agent_names: Optional[List[str]] = None,
    ) -> MultiAgentResult:
        self._ws_server.set_planning_status("planning")

        result = self._planner.plan_multi_agent(agent_tasks, agent_names)

        if result.success:
            self._current_multi_plan = result
            agent_colors = [self._planner.get_agent_color(i) for i in range(len(agent_tasks))]
            self._ws_server.set_agent_waypoints(
                result.agent_waypoints,
                agent_colors,
                result.agent_names
            )
            self._ws_server.set_planning_status("success")
            print(f"[MULTI-PLAN] Success: {len(result.agent_waypoints)} agents, "
                  f"makespan: {result.makespan:.1f}s, "
                  f"conflicts resolved: {result.conflicts_resolved}")
        else:
            self._ws_server.set_planning_status("failed")
            print(f"[MULTI-PLAN] Failed: {result.message}")

        return result

    def execute_plan(self) -> None:
        if self._current_plan and self._current_plan.waypoints:
            self._drone_manager.set_waypoints("drone_0", self._current_plan.waypoints)
            self._drone_manager.start_execution("drone_0")
            print("[EXEC] Execution started")

    def execute_multi_plan(self) -> None:
        if self._current_multi_plan and self._current_multi_plan.agent_waypoints:
            for i, (name, waypoints) in enumerate(zip(
                self._current_multi_plan.agent_names,
                self._current_multi_plan.agent_waypoints
            )):
                self._drone_manager.set_waypoints(name, waypoints)
                self._drone_manager.start_execution(name)
            print(f"[EXEC] Multi-agent execution started: {len(self._current_multi_plan.agent_waypoints)} drones")

    def stop_execution(self) -> None:
        self._drone_manager.stop_all()
        print("[EXEC] All executions stopped")

    def emergency_return_drone(self, agent_id: str) -> None:
        self._handle_emergency_return(agent_id)

    def set_home_position(self, pos: Vec3) -> None:
        self._home_position = pos

    def get_status(self) -> dict:
        return {
            "planner": {
                "type": self._planner.planner_type,
                "resolution": self._planner.resolution,
            },
            "drones": self._drone_manager.get_all_states(),
            "telemetry": self._telemetry.get_current(),
            "health": self._telemetry.get_health_summary(),
        }

    def start(self) -> None:
        self._running = True
        self._ws_server.start()
        self._telemetry.start()
        self._start_state_updater()
        print("[GATEWAY] Started")

    def stop(self) -> None:
        self._running = False
        self.stop_execution()
        self._telemetry.stop()
        self._ws_server.stop()
        print("[GATEWAY] Stopped")

    def run_demo(self) -> None:
        print("\n" + "=" * 60)
        print("  WAREHOUSE MULTI-DRONE PATH PLANNING DEMO")
        print("=" * 60 + "\n")

        self.configure_warehouse(
            length=30.0,
            width=20.0,
            height=5.0,
            num_rows=5,
            num_cols=6,
            shelf_height=3.0,
            shelf_width=1.5,
            aisle_width=1.5,
        )

        agent_tasks = [
            (Vec3(1.0, 1.0, 2.0), Vec3(28.0, 18.0, 2.0)),
            (Vec3(28.0, 1.0, 2.0), Vec3(1.0, 18.0, 2.0)),
        ]
        agent_names = ["drone_0", "drone_1"]

        print(f"\n[MULTI-PLAN] Computing paths for {len(agent_tasks)} agents...")
        for i, (start, goal) in enumerate(agent_tasks):
            print(f"  Agent {i} ({agent_names[i]}): "
                  f"({start.x}, {start.y}, {start.z}) -> ({goal.x}, {goal.y}, {goal.z})")

        import time as t
        t0 = t.time()
        result = self.plan_multi_agent(agent_tasks, agent_names)
        t1 = t.time()

        print(f"  Compute time: {(t1 - t0) * 1000:.1f} ms")

        if result.success:
            print(f"\n[EXEC] Executing paths...")
            self.execute_multi_plan()

            print(f"[MON] Monitoring for 60 seconds...")
            try:
                for i in range(60):
                    states = self._drone_manager.get_all_states()

                    status_str = ""
                    for agent_id, state in states.items():
                        status_str += (
                            f"  [{agent_id}] "
                            f"Pos: ({state['position']['x']:.1f}, "
                            f"{state['position']['y']:.1f}, "
                            f"{state['position']['z']:.1f}) | "
                            f"Progress: {state['progress']:.0f}% | "
                            f"Battery: {state['battery']:.1f}% | "
                            f"{'FLYING' if state['is_flying'] else 'IDLE'}"
                            f"{' [EMERGENCY]' if state['emergency_active'] else ''}"
                        )
                        status_str += "\n"

                    print(f"\n[{i+1:2d}s]")
                    print(status_str)

                    all_done = all(
                        s["progress"] >= 100 or not s["is_flying"]
                        for s in states.values()
                    )
                    if all_done:
                        print("\n[OK] All paths execution complete!")
                        break

                    time.sleep(1)

            except KeyboardInterrupt:
                print("\n[STOP] Demo interrupted")
        else:
            print("[DEMO] Planning failed!")


def main():
    parser = argparse.ArgumentParser(
        description="Warehouse Drone Path Planning Gateway"
    )
    parser.add_argument(
        "--mode",
        choices=["demo", "server", "single", "multi"],
        default="multi",
        help="Run mode",
    )
    parser.add_argument("--resolution", type=float, default=0.1)
    parser.add_argument("--margin", type=float, default=0.15)
    parser.add_argument("--safety-distance", type=float, default=1.5)
    parser.add_argument("--ws-host", default="0.0.0.0")
    parser.add_argument("--ws-port", type=int, default=8765)
    parser.add_argument("--num-drones", type=int, default=2)

    args = parser.parse_args()

    gateway = DroneGateway(
        resolution=args.resolution,
        margin=args.margin,
        safety_distance=args.safety_distance,
        ws_host=args.ws_host,
        ws_port=args.ws_port,
        num_drones=args.num_drones,
    )

    def signal_handler(sig, frame):
        print("\n[SHUTDOWN] Received signal, stopping...")
        gateway.stop()
        exit(0)

    signal.signal(signal.SIGINT, signal_handler)
    signal.signal(signal.SIGTERM, signal_handler)

    gateway.start()

    if args.mode == "demo":
        gateway.run_demo()
    elif args.mode == "multi":
        gateway.run_demo()
    elif args.mode == "single":
        gateway.run_demo()
    else:
        print("[SERVER] Running in server mode (Ctrl+C to stop)")
        try:
            while True:
                time.sleep(1)
        except KeyboardInterrupt:
            pass

    gateway.stop()


if __name__ == "__main__":
    main()
