"""
Warehouse Drone Path Planner - ROS Gateway

This module bridges the C++ planner engine with ROS, handling:
- Path planning requests
- Waypoint publishing
- Drone telemetry (battery, position)
- WebSocket streaming to frontend
"""

__version__ = "1.0.0"
