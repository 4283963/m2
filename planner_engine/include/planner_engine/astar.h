#pragma once

#include "planner_engine/types.h"
#include "planner_engine/grid_map.h"
#include <vector>
#include <queue>
#include <unordered_map>
#include <memory>

namespace planner_engine {

struct AStarNode {
    GridCell cell;
    double g_cost = 0.0;
    double f_cost = 0.0;
    GridCell parent;
    bool has_parent = false;

    bool operator>(const AStarNode& other) const {
        return f_cost > other.f_cost;
    }
};

struct AStarNodeHash {
    size_t operator()(const GridCell& cell) const {
        return GridCellHash{}(cell);
    }
};

class AStarPlanner {
public:
    AStarPlanner();

    void setHeuristicWeight(double weight) { heuristic_weight_ = weight; }
    void setMaxIterations(int max_iter) { max_iterations_ = max_iter; }

    PlanningResult plan(const Vec3& start,
                        const Vec3& goal,
                        const GridMap& grid_map,
                        const std::vector<Obstacle>& obstacles);

    double heuristic(const GridCell& a, const GridCell& b, double resolution) const;

private:
    double heuristic_weight_ = 1.0;
    int max_iterations_ = 100000;

    double moveCost(const GridCell& a, const GridCell& b, double resolution) const;
    std::vector<GridCell> reconstructPath(
        const std::unordered_map<GridCell, GridCell, GridCellHash>& came_from,
        const GridCell& current) const;
};

} // namespace planner_engine
