"""
ROS Publisher - Publishes waypoint trajectories to the drone flight controller.

Handles conversion of planner output to ROS message formats
and publishes to the appropriate topics.
"""

import time
import threading
from dataclasses import dataclass, field
from typing import List, Callable, Optional

try:
    import rospy
    import std_msgs.msg
    import geometry_msgs.msg
    import nav_msgs.msg
    import trajectory_msgs.msg
    ROS_AVAILABLE = True
except ImportError:
    ROS_AVAILABLE = False
    print("[WARNING] ROS not available, running in simulation mode")

from .planner_client import Waypoint, Vec3


@dataclass
class DroneState:
    position: Vec3 = field(default_factory=Vec3)
    velocity: Vec3 = field(default_factory=Vec3)
    battery: float = 100.0
    current_waypoint: int = 0
    is_flying: bool = False
    last_update: float = 0.0


class ROSPublisher:
    """Publishes planned trajectories and drone commands via ROS."""

    def __init__(
        self,
        node_name: str = "drone_path_gateway",
        waypoint_topic: str = "/drone/waypoints",
        cmd_topic: str = "/drone/cmd_vel",
        state_topic: str = "/drone/state",
    ):
        self.node_name = node_name
        self.waypoint_topic = waypoint_topic
        self.cmd_topic = cmd_topic
        self.state_topic = state_topic

        self._current_waypoints: List[Waypoint] = []
        self._current_index: int = 0
        self._drone_state: DroneState = DroneState()
        self._running: bool = False
        self._publish_thread: Optional[threading.Thread] = None
        self._callbacks: List[Callable] = []

        if ROS_AVAILABLE:
            self._init_ros()
        else:
            self._init_simulated()

    def _init_ros(self) -> None:
        rospy.init_node(self.node_name, anonymous=True)

        self._waypoint_pub = rospy.Publisher(
            self.waypoint_topic,
            trajectory_msgs.msg.JointTrajectory,
            queue_size=10,
        )

        self._cmd_pub = rospy.Publisher(
            self.cmd_topic,
            geometry_msgs.msg.Twist,
            queue_size=10,
        )

        self._state_sub = rospy.Subscriber(
            self.state_topic,
            nav_msgs.msg.Odometry,
            self._state_callback,
        )

        rospy.loginfo(f"[{self.node_name}] Initialized ROS publishers")

    def _init_simulated(self) -> None:
        self._waypoint_pub = None
        self._cmd_pub = None
        self._state_sub = None
        print(f"[{self.node_name}] Initialized in simulation mode")

    def _state_callback(self, msg) -> None:
        self._drone_state.position = Vec3(
            x=msg.pose.pose.position.x,
            y=msg.pose.pose.position.y,
            z=msg.pose.pose.position.z,
        )
        self._drone_state.velocity = Vec3(
            x=msg.twist.twist.linear.x,
            y=msg.twist.twist.linear.y,
            z=msg.twist.twist.linear.z,
        )
        self._drone_state.last_update = time.time()

        for cb in self._callbacks:
            try:
                cb(self._drone_state)
            except Exception as e:
                print(f"[ERROR] State callback failed: {e}")

    def on_state_update(self, callback: Callable) -> None:
        self._callbacks.append(callback)

    def publish_waypoints(self, waypoints: List[Waypoint]) -> None:
        self._current_waypoints = waypoints
        self._current_index = 0

        if ROS_AVAILABLE and self._waypoint_pub:
            traj_msg = trajectory_msgs.msg.JointTrajectory()
            traj_msg.header.stamp = rospy.Time.now()
            traj_msg.joint_names = ["x", "y", "z", "yaw"]

            for wp in waypoints:
                point = trajectory_msgs.msg.JointTrajectoryPoint()
                point.positions = [
                    wp.position.x,
                    wp.position.y,
                    wp.position.z,
                    wp.yaw,
                ]
                point.velocities = [wp.speed, wp.speed, wp.speed, 0.0]
                traj_msg.points.append(point)

            self._waypoint_pub.publish(traj_msg)
            rospy.loginfo(
                f"Published {len(waypoints)} waypoints"
            )
        else:
            print(f"[SIM] Published {len(waypoints)} waypoints")

    def publish_command(self, linear: Vec3, angular: Vec3) -> None:
        if ROS_AVAILABLE and self._cmd_pub:
            cmd = geometry_msgs.msg.Twist()
            cmd.linear.x = linear.x
            cmd.linear.y = linear.y
            cmd.linear.z = linear.z
            cmd.angular.x = angular.x
            cmd.angular.y = angular.y
            cmd.angular.z = angular.z
            self._cmd_pub.publish(cmd)
        else:
            pass

    def start_execution(self) -> None:
        self._running = True
        self._publish_thread = threading.Thread(target=self._execute_loop, daemon=True)
        self._publish_thread.start()

    def stop_execution(self) -> None:
        self._running = False
        if self._publish_thread:
            self._publish_thread.join(timeout=5.0)

    def _execute_loop(self) -> None:
        rate = 10.0
        dt = 1.0 / rate
        MIN_SAFE_DISTANCE = 1e-6
        WAYPOINT_REACH_THRESHOLD = 0.15
        STUCK_THRESHOLD = 0.001
        STUCK_MAX_COUNT = 50

        stuck_count = 0
        last_position = None

        while self._running and self._current_index < len(self._current_waypoints):
            if not ROS_AVAILABLE:
                target_wp = self._current_waypoints[self._current_index]
                self._drone_state.current_waypoint = self._current_index

                import math
                dx = target_wp.position.x - self._drone_state.position.x
                dy = target_wp.position.y - self._drone_state.position.y
                dz = target_wp.position.z - self._drone_state.position.z
                dist_sq = dx * dx + dy * dy + dz * dz

                if dist_sq < STUCK_THRESHOLD * STUCK_THRESHOLD:
                    self._current_index += 1
                    stuck_count = 0
                    last_position = None
                    for cb in self._callbacks:
                        try:
                            cb(self._drone_state)
                        except Exception:
                            pass
                elif dist_sq < MIN_SAFE_DISTANCE * MIN_SAFE_DISTANCE:
                    if last_position is not None:
                        movement_sq = (
                            (self._drone_state.position.x - last_position.x) ** 2 +
                            (self._drone_state.position.y - last_position.y) ** 2 +
                            (self._drone_state.position.z - last_position.z) ** 2
                        )
                        if movement_sq < MIN_SAFE_DISTANCE * MIN_SAFE_DISTANCE:
                            stuck_count += 1
                            if stuck_count >= STUCK_MAX_COUNT:
                                print(f"[WARN] Stuck detected at waypoint {self._current_index}, forcing advance")
                                self._current_index += 1
                                stuck_count = 0
                                last_position = None
                        else:
                            stuck_count = 0
                    last_position = Vec3(
                        x=self._drone_state.position.x,
                        y=self._drone_state.position.y,
                        z=self._drone_state.position.z,
                    )
                    self._current_index += 1
                    for cb in self._callbacks:
                        try:
                            cb(self._drone_state)
                        except Exception:
                            pass
                else:
                    dist = math.sqrt(dist_sq)
                    if dist < WAYPOINT_REACH_THRESHOLD:
                        self._current_index += 1
                        stuck_count = 0
                        last_position = None
                        for cb in self._callbacks:
                            try:
                                cb(self._drone_state)
                            except Exception:
                                pass
                    else:
                        speed = target_wp.speed if target_wp.speed > 0 else 1.0
                        move_dist = min(speed * dt, dist)
                        self._drone_state.position.x += (dx / dist) * move_dist
                        self._drone_state.position.y += (dy / dist) * move_dist
                        self._drone_state.position.z += (dz / dist) * move_dist
                        self._drone_state.battery = max(
                            0, self._drone_state.battery - 0.01
                        )
                        self._drone_state.last_update = time.time()

                        for cb in self._callbacks:
                            try:
                                cb(self._drone_state)
                            except Exception:
                                pass

            time.sleep(dt)

    def get_drone_state(self) -> DroneState:
        return self._drone_state

    def get_progress(self) -> dict:
        total = len(self._current_waypoints)
        return {
            "current_index": self._current_index,
            "total_waypoints": total,
            "progress": (self._current_index / total * 100) if total > 0 else 0,
            "battery": self._drone_state.battery,
            "position": {
                "x": self._drone_state.position.x,
                "y": self._drone_state.position.y,
                "z": self._drone_state.position.z,
            },
            "is_flying": self._running,
        }


class MultiDroneManager:
    """Manages multiple drones for simultaneous operation."""

    def __init__(self, num_drones: int = 2):
        self._drones: List[dict] = []
        self._threads: List[threading.Thread] = []
        self._emergency_waypoints: dict = {}

        for i in range(num_drones):
            self._drones.append({
                "id": f"drone_{i}",
                "state": DroneState(),
                "waypoints": [],
                "current_index": 0,
                "running": False,
                "emergency_active": False,
            })

    def get_drone(self, agent_id: str) -> Optional[dict]:
        for drone in self._drones:
            if drone["id"] == agent_id:
                return drone
        return None

    def get_all_drones(self) -> List[dict]:
        return self._drones

    def set_waypoints(self, agent_id: str, waypoints: List[Waypoint]) -> None:
        drone = self.get_drone(agent_id)
        if drone:
            drone["waypoints"] = waypoints
            drone["current_index"] = 0
            drone["emergency_active"] = False
            print(f"[{agent_id}] Set {len(waypoints)} waypoints")

    def start_execution(self, agent_id: str) -> None:
        drone = self.get_drone(agent_id)
        if drone and not drone["running"]:
            drone["running"] = True
            thread = threading.Thread(
                target=self._execute_loop, args=(agent_id,), daemon=True
            )
            self._threads.append(thread)
            thread.start()
            print(f"[{agent_id}] Execution started")

    def stop_execution(self, agent_id: str) -> None:
        drone = self.get_drone(agent_id)
        if drone:
            drone["running"] = False

    def stop_all(self) -> None:
        for drone in self._drones:
            drone["running"] = False

    def emergency_return(self, agent_id: str, home_wps: List[Waypoint]) -> None:
        drone = self.get_drone(agent_id)
        if drone:
            drone["waypoints"] = home_wps
            drone["current_index"] = 0
            drone["emergency_active"] = True
            if not drone["running"]:
                drone["running"] = True
                thread = threading.Thread(
                    target=self._execute_loop, args=(agent_id,), daemon=True
                )
                self._threads.append(thread)
                thread.start()
            print(f"[{agent_id}] Emergency return activated")

    def _execute_loop(self, agent_id: str) -> None:
        drone = self.get_drone(agent_id)
        if not drone:
            return

        rate = 10.0
        dt = 1.0 / rate
        MIN_SAFE_DISTANCE = 1e-6
        WAYPOINT_REACH_THRESHOLD = 0.15
        STUCK_THRESHOLD = 0.001
        STUCK_MAX_COUNT = 50

        stuck_count = 0
        last_position = None

        while drone["running"] and drone["current_index"] < len(drone["waypoints"]):
            import math
            target_wp = drone["waypoints"][drone["current_index"]]
            state = drone["state"]
            state.current_waypoint = drone["current_index"]

            dx = target_wp.position.x - state.position.x
            dy = target_wp.position.y - state.position.y
            dz = target_wp.position.z - state.position.z
            dist_sq = dx * dx + dy * dy + dz * dz

            if dist_sq < STUCK_THRESHOLD * STUCK_THRESHOLD:
                drone["current_index"] += 1
                stuck_count = 0
                last_position = None
            elif dist_sq < MIN_SAFE_DISTANCE * MIN_SAFE_DISTANCE:
                if last_position is not None:
                    movement_sq = (
                        (state.position.x - last_position.x) ** 2 +
                        (state.position.y - last_position.y) ** 2 +
                        (state.position.z - last_position.z) ** 2
                    )
                    if movement_sq < MIN_SAFE_DISTANCE * MIN_SAFE_DISTANCE:
                        stuck_count += 1
                        if stuck_count >= STUCK_MAX_COUNT:
                            print(f"[{agent_id}] Stuck detected, forcing advance")
                            drone["current_index"] += 1
                            stuck_count = 0
                            last_position = None
                    else:
                        stuck_count = 0
                last_position = Vec3(
                    x=state.position.x, y=state.position.y, z=state.position.z
                )
                drone["current_index"] += 1
            else:
                dist = math.sqrt(dist_sq)
                if dist < WAYPOINT_REACH_THRESHOLD:
                    drone["current_index"] += 1
                    stuck_count = 0
                    last_position = None
                else:
                    speed = target_wp.speed if target_wp.speed > 0 else 1.0
                    move_dist = min(speed * dt, dist)
                    state.position.x += (dx / dist) * move_dist
                    state.position.y += (dy / dist) * move_dist
                    state.position.z += (dz / dist) * move_dist
                    state.battery = max(0, state.battery - 0.01)
                    state.last_update = time.time()

            time.sleep(dt)

        drone["running"] = False
        print(f"[{agent_id}] Execution finished")

    def get_state(self, agent_id: str) -> Optional[DroneState]:
        drone = self.get_drone(agent_id)
        return drone["state"] if drone else None

    def get_all_states(self) -> dict:
        states = {}
        for drone in self._drones:
            states[drone["id"]] = {
                "position": {
                    "x": drone["state"].position.x,
                    "y": drone["state"].position.y,
                    "z": drone["state"].position.z,
                },
                "battery": drone["state"].battery,
                "current_waypoint": drone["current_index"],
                "total_waypoints": len(drone["waypoints"]),
                "progress": (drone["current_index"] / len(drone["waypoints"]) * 100) if len(drone["waypoints"]) > 0 else 0,
                "is_flying": drone["running"],
                "emergency_active": drone["emergency_active"],
            }
        return states
