#pragma once

#include "planner_engine/types.h"
#include "planner_engine/grid_map.h"
#include "planner_engine/astar.h"
#include "planner_engine/conflict_detector.h"
#include <vector>
#include <unordered_set>
#include <memory>
#include <queue>

namespace planner_engine {

struct CBSNode {
    std::vector<AgentPath> paths;
    std::vector<std::vector<Constraint>> constraints;
    double cost = 0.0;

    bool operator>(const CBSNode& other) const {
        return cost > other.cost;
    }
};

struct CBSNodeHash {
    size_t operator()(const CBSNode& node) const {
        size_t hash = 0;
        for (const auto& path : node.paths) {
            for (const auto& state : path.states) {
                hash ^= GridCellHash{}(state.cell) + 0x9e3779b9 + (hash << 6) + (hash >> 2);
            }
        }
        return hash;
    }
};

class CBSPlanner {
public:
    CBSPlanner();

    void setSafetyDistance(double distance) { safety_distance_ = distance; }
    void setMaxIterations(int max_iter) { max_iterations_ = max_iter; }
    void setHeuristicWeight(double weight) { heuristic_weight_ = weight; }

    MultiAgentResult plan(
        const std::vector<std::pair<Vec3, Vec3>>& agent_tasks,
        const std::vector<std::string>& agent_names,
        const GridMap& grid_map,
        const std::vector<Obstacle>& obstacles);

    MultiAgentResult planWithDynamicReplan(
        const std::vector<std::pair<Vec3, Vec3>>& agent_tasks,
        const std::vector<std::string>& agent_names,
        const std::vector<Vec3>& current_positions,
        const GridMap& grid_map,
        const std::vector<Obstacle>& obstacles);

    std::vector<Waypoint> emergencyReturn(
        const Vec3& current_position,
        const Vec3& home_position,
        const GridMap& grid_map,
        const std::vector<Obstacle>& obstacles,
        const std::vector<AgentPath>& other_agent_paths);

private:
    double safety_distance_ = 1.5;
    int max_iterations_ = 1000;
    double heuristic_weight_ = 1.2;
    AStarPlanner low_level_planner_;
    ConflictDetector conflict_detector_;

    AgentPath planSingleAgent(
        int agent_id,
        const Vec3& start,
        const Vec3& goal,
        const std::vector<Constraint>& constraints,
        const GridMap& grid_map,
        const std::vector<Obstacle>& obstacles);

    std::vector<Waypoint> convertToWaypoints(
        const AgentPath& path,
        const GridMap& grid_map);

    double computeCost(const std::vector<AgentPath>& paths) const;

    std::vector<Constraint> generateConstraints(
        const Conflict& conflict,
        const std::vector<AgentPath>& paths);

    bool validateConstraints(
        const GridCell& cell,
        int timestep,
        const std::vector<Constraint>& constraints) const;
};

} // namespace planner_engine
