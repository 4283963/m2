#pragma once

#include "planner_engine/types.h"
#include "planner_engine/grid_map.h"
#include <vector>
#include <unordered_map>
#include <set>

namespace planner_engine {

struct DStarNode {
    GridCell cell;
    double g = std::numeric_limits<double>::infinity();
    double rhs = std::numeric_limits<double>::infinity();
    double key1 = 0.0;
    double key2 = 0.0;

    bool operator<(const DStarNode& other) const {
        if (key1 != other.key1) return key1 < other.key1;
        return key2 < other.key2;
    }
};

class DStarPlanner {
public:
    DStarPlanner();

    void setMaxIterations(int max_iter) { max_iterations_ = max_iter; }
    void setInflationRadius(double radius) { inflation_radius_ = radius; }

    PlanningResult plan(const Vec3& start,
                        const Vec3& goal,
                        const GridMap& grid_map,
                        const std::vector<Obstacle>& obstacles);

    PlanningResult replan(const Vec3& current_start,
                          const GridMap& grid_map,
                          const std::vector<Obstacle>& new_obstacles);

    void updateObstacles(const std::vector<Obstacle>& obstacles);

private:
    double max_iterations_ = 50000;
    double inflation_radius_ = 0.15;

    GridCell start_cell_;
    GridCell goal_cell_;
    GridMap current_grid_map_;
    std::vector<Obstacle> current_obstacles_;

    std::unordered_map<GridCell, DStarNode, GridCellHash> nodes_;
    std::set<DStarNode> open_list_;

    void initialize();
    double calculateKey(const GridCell& cell, const GridCell& start) const;
    void updateVertex(const GridCell& cell);
    void computeShortestPath(const GridCell& start);
    double cost(const GridCell& a, const GridCell& b) const;
    std::vector<GridCell> extractPath(const GridCell& start, const GridCell& goal) const;
    DStarNode& getNode(const GridCell& cell);
};

} // namespace planner_engine
