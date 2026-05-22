"""
Telemetry Subscriber - Receives and processes drone telemetry data.

Handles battery status, position updates, and flight state
from the drone's onboard computer.
"""

import time
import json
import threading
from dataclasses import dataclass, field, asdict
from typing import List, Callable, Optional, Dict, Any
from collections import deque

from .planner_client import Vec3
from .ros_publisher import DroneState


@dataclass
class TelemetryData:
    timestamp: float = 0.0
    position: Vec3 = field(default_factory=Vec3)
    velocity: Vec3 = field(default_factory=Vec3)
    battery: float = 100.0
    battery_voltage: float = 11.1
    battery_current: float = 0.0
    altitude: float = 0.0
    temperature: float = 25.0
    signal_strength: float = 100.0
    gps_fix: int = 0
    satellites: int = 0
    flight_mode: str = "IDLE"
    is_armed: bool = False
    error_code: int = 0
    error_message: str = ""


class TelemetrySubscriber:
    """Subscribes to drone telemetry and manages state history."""

    def __init__(
        self,
        max_history: int = 1000,
        update_rate: float = 10.0,
    ):
        self._max_history = max_history
        self._update_rate = update_rate
        self._telemetry: TelemetryData = TelemetryData()
        self._history: deque = deque(maxlen=max_history)
        self._callbacks: List[Callable] = []
        self._running: bool = False
        self._poll_thread: Optional[threading.Thread] = None
        self._lock = threading.Lock()

        try:
            import rospy
            import sensor_msgs.msg
            import geometry_msgs.msg
            import mavros_msgs.msg
            self._ros_available = True
        except ImportError:
            self._ros_available = False
            print("[WARNING] ROS not available for telemetry")

    def start(self) -> None:
        self._running = True
        self._poll_thread = threading.Thread(target=self._poll_loop, daemon=True)
        self._poll_thread.start()

    def stop(self) -> None:
        self._running = False
        if self._poll_thread:
            self._poll_thread.join(timeout=5.0)

    def _poll_loop(self) -> None:
        dt = 1.0 / self._update_rate
        while self._running:
            if self._ros_available:
                self._poll_ros()
            else:
                self._poll_simulated()

            with self._lock:
                self._telemetry.timestamp = time.time()
                snapshot = TelemetryData(**{
                    **asdict(self._telemetry),
                    "position": Vec3(**asdict(self._telemetry.position)),
                    "velocity": Vec3(**asdict(self._telemetry.velocity)),
                })
                self._history.append(snapshot)

            for cb in self._callbacks:
                try:
                    cb(snapshot)
                except Exception as e:
                    print(f"[ERROR] Telemetry callback failed: {e}")

            time.sleep(dt)

    def _poll_ros(self) -> None:
        try:
            import rospy
            data = rospy.wait_for_message(
                "/mavros/global_position/local",
                Any,
                timeout=0.1,
            )
            if data:
                self._telemetry.position.x = data.pose.pose.position.x
                self._telemetry.position.y = data.pose.pose.position.y
                self._telemetry.position.z = data.pose.pose.position.z
        except Exception:
            pass

    def _poll_simulated(self) -> None:
        pass

    def update_from_drone_state(self, state: DroneState) -> None:
        with self._lock:
            self._telemetry.position = Vec3(
                x=state.position.x,
                y=state.position.y,
                z=state.position.z,
            )
            self._telemetry.battery = state.battery
            self._telemetry.altitude = state.position.z
            self._telemetry.flight_mode = "FLYING" if state.is_flying else "HOVER"
            self._telemetry.timestamp = time.time()

    def update_manual(
        self,
        position: Optional[Vec3] = None,
        battery: Optional[float] = None,
        flight_mode: Optional[str] = None,
    ) -> None:
        with self._lock:
            if position:
                self._telemetry.position = position
            if battery is not None:
                self._telemetry.battery = max(0.0, min(100.0, battery))
            if flight_mode:
                self._telemetry.flight_mode = flight_mode
            self._telemetry.timestamp = time.time()

    def on_update(self, callback: Callable) -> None:
        self._callbacks.append(callback)

    def get_current(self) -> TelemetryData:
        with self._lock:
            return TelemetryData(**{
                **asdict(self._telemetry),
                "position": Vec3(**asdict(self._telemetry.position)),
                "velocity": Vec3(**asdict(self._telemetry.velocity)),
            })

    def get_history(self, limit: Optional[int] = None) -> List[TelemetryData]:
        with self._lock:
            if limit:
                return list(self._history)[-limit:]
            return list(self._history)

    def get_battery_status(self) -> Dict[str, Any]:
        t = self.get_current()
        return {
            "battery": t.battery,
            "voltage": t.battery_voltage,
            "current": t.battery_current,
            "is_low": t.battery < 20.0,
            "is_critical": t.battery < 10.0,
            "estimated_time_remaining": t.battery * 3.6,
        }

    def get_signal_status(self) -> Dict[str, Any]:
        t = self.get_current()
        return {
            "strength": t.signal_strength,
            "gps_fix": t.gps_fix,
            "satellites": t.satellites,
            "is_connected": t.signal_strength > 30.0,
        }

    def get_health_summary(self) -> Dict[str, Any]:
        t = self.get_current()
        battery_status = self.get_battery_status()
        signal_status = self.get_signal_status()

        health = "GOOD"
        issues: List[str] = []

        if battery_status["is_critical"]:
            health = "CRITICAL"
            issues.append("Critical battery level")
        elif battery_status["is_low"]:
            health = "WARNING"
            issues.append("Low battery")

        if not signal_status["is_connected"]:
            health = "WARNING" if health != "CRITICAL" else health
            issues.append("Weak signal")

        if t.error_code != 0:
            health = "ERROR"
            issues.append(t.error_message)

        return {
            "health": health,
            "issues": issues,
            "battery": battery_status,
            "signal": signal_status,
            "temperature": t.temperature,
            "flight_mode": t.flight_mode,
        }
