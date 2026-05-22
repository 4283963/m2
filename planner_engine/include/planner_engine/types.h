#pragma once

#include <vector>
#include <cmath>
#include <string>
#include <functional>

namespace planner_engine {

struct GridCell {
    int x = 0;
    int y = 0;
    int z = 0;
    bool occupied = false;

    GridCell() = default;
    GridCell(int x_, int y_, int z_) : x(x_), y(y_), z(z_) {}

    bool operator==(const GridCell& other) const {
        return x == other.x && y == other.y && z == other.z;
    }

    bool operator!=(const GridCell& other) const {
        return !(*this == other);
    }
};

struct GridCellHash {
    size_t operator()(const GridCell& cell) const {
        size_t h1 = std::hash<int>{}(cell.x);
        size_t h2 = std::hash<int>{}(cell.y);
        size_t h3 = std::hash<int>{}(cell.z);
        return h1 ^ (h2 << 1) ^ (h3 << 2);
    }
};

struct Vec3 {
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;

    Vec3() = default;
    Vec3(double x_, double y_, double z_) : x(x_), y(y_), z(z_) {}

    double distance(const Vec3& other) const {
        double dx = x - other.x;
        double dy = y - other.y;
        double dz = z - other.z;
        return std::sqrt(dx * dx + dy * dy + dz * dz);
    }

    Vec3 operator+(const Vec3& other) const {
        return {x + other.x, y + other.y, z + other.z};
    }

    Vec3 operator-(const Vec3& other) const {
        return {x - other.x, y - other.y, z - other.z};
    }

    bool operator==(const Vec3& other) const {
        return x == other.x && y == other.y && z == other.z;
    }
};

struct Waypoint {
    Vec3 position;
    double yaw = 0.0;
    double speed = 1.0;
    bool is_waypoint = true;
    std::string action = "hover";
};

struct Obstacle {
    Vec3 min;
    Vec3 max;
    std::string id;
    std::string type = "shelf";
};

struct BoundingBox {
    Vec3 min;
    Vec3 max;
};

struct PlanningResult {
    bool success = false;
    std::string message;
    std::vector<Waypoint> waypoints;
    double total_distance = 0.0;
    double total_time = 0.0;
    int iterations = 0;
};

struct AgentState {
    GridCell cell;
    int timestep = 0;

    AgentState() = default;
    AgentState(GridCell c, int t) : cell(c), timestep(t) {}

    bool operator==(const AgentState& other) const {
        return cell == other.cell && timestep == other.timestep;
    }
};

struct AgentPath {
    int agent_id = 0;
    std::string agent_name;
    std::vector<AgentState> states;
    double total_distance = 0.0;
    double total_time = 0.0;
    Vec3 start_pos;
    Vec3 goal_pos;
};

struct MultiAgentResult {
    bool success = false;
    std::string message;
    std::vector<AgentPath> agent_paths;
    std::vector<std::vector<Waypoint>> agent_waypoints;
    double makespan = 0.0;
    int cbs_iterations = 0;
    int conflicts_resolved = 0;
};

struct Conflict {
    int agent1_id = -1;
    int agent2_id = -1;
    GridCell cell1;
    GridCell cell2;
    int timestep = -1;
    enum Type { VERTEX, EDGE } type = VERTEX;
};

struct Constraint {
    int agent_id = -1;
    GridCell cell;
    int timestep = -1;
    bool is_vertex = true;
    GridCell edge_from;
    GridCell edge_to;
};

} // namespace planner_engine
