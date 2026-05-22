#include "planner_engine/astar.h"
#include <algorithm>
#include <cmath>

namespace planner_engine {

AStarPlanner::AStarPlanner() = default;

double AStarPlanner::heuristic(const GridCell& a, const GridCell& b, double resolution) const {
    int dx = std::abs(a.x - b.x);
    int dy = std::abs(a.y - b.y);
    int dz = std::abs(a.z - b.z);
    double d1 = std::sqrt(2.0) * (std::min({dx, dy, dz}));
    double d2 = (std::abs(dx - dy) + std::abs(dy - dz) + std::abs(dz - dx)) * 0.5;
    return (d1 + d2) * resolution;
}

double AStarPlanner::moveCost(const GridCell& a, const GridCell& b, double resolution) const {
    int dx = std::abs(a.x - b.x);
    int dy = std::abs(a.y - b.y);
    int dz = std::abs(a.z - b.z);
    double dist = std::sqrt(dx * dx + dy * dy + dz * dz);
    return dist * resolution;
}

std::vector<GridCell> AStarPlanner::reconstructPath(
    const std::unordered_map<GridCell, GridCell, GridCellHash>& came_from,
    const GridCell& current) const {

    std::vector<GridCell> path;
    GridCell cell = current;
    while (came_from.find(cell) != came_from.end()) {
        path.push_back(cell);
        cell = came_from.at(cell);
    }
    path.push_back(cell);
    std::reverse(path.begin(), path.end());
    return path;
}

PlanningResult AStarPlanner::plan(const Vec3& start,
                                   const Vec3& goal,
                                   const GridMap& grid_map,
                                   const std::vector<Obstacle>& obstacles) {
    PlanningResult result;

    GridCell start_cell = grid_map.worldToGrid(start);
    GridCell goal_cell = grid_map.worldToGrid(goal);

    if (!grid_map.inBounds(start_cell)) {
        result.message = "Start position out of bounds";
        return result;
    }
    if (!grid_map.inBounds(goal_cell)) {
        result.message = "Goal position out of bounds";
        return result;
    }
    if (grid_map.isOccupied(start_cell)) {
        result.message = "Start position is occupied";
        return result;
    }
    if (grid_map.isOccupied(goal_cell)) {
        result.message = "Goal position is occupied";
        return result;
    }

    std::priority_queue<AStarNode, std::vector<AStarNode>, std::greater<AStarNode>> open_list;
    std::unordered_map<GridCell, double, GridCellHash> g_score;
    std::unordered_map<GridCell, GridCell, GridCellHash> came_from;

    double resolution = grid_map.getResolution();

    AStarNode start_node;
    start_node.cell = start_cell;
    start_node.g_cost = 0.0;
    start_node.f_cost = heuristic(start_cell, goal_cell, resolution) * heuristic_weight_;
    open_list.push(start_node);
    g_score[start_cell] = 0.0;

    int iterations = 0;

    while (!open_list.empty() && iterations < max_iterations_) {
        iterations++;
        AStarNode current = open_list.top();
        open_list.pop();

        if (current.cell == goal_cell) {
            std::vector<GridCell> grid_path = reconstructPath(came_from, current.cell);

            double total_distance = 0.0;
            for (size_t i = 0; i < grid_path.size(); ++i) {
                Waypoint wp;
                wp.position = grid_map.gridToWorld(grid_path[i]);
                if (i > 0) {
                    total_distance += wp.position.distance(result.waypoints.back().position);
                }
                if (i < grid_path.size() - 1) {
                    const Vec3& curr = wp.position;
                    const Vec3& next = grid_map.gridToWorld(grid_path[i + 1]);
                    double dx = next.x - curr.x;
                    double dy = next.y - curr.y;
                    wp.yaw = std::atan2(dy, dx);
                }
                result.waypoints.push_back(wp);
            }

            result.success = true;
            result.total_distance = total_distance;
            result.total_time = total_distance / 1.5;
            result.iterations = iterations;
            result.message = "Path found successfully";
            return result;
        }

        std::vector<GridCell> neighbors = grid_map.getNeighbors(current.cell);
        for (const auto& neighbor : neighbors) {
            double tentative_g = current.g_cost + moveCost(current.cell, neighbor, resolution);

            if (g_score.find(neighbor) == g_score.end() || tentative_g < g_score[neighbor]) {
                came_from[neighbor] = current.cell;
                g_score[neighbor] = tentative_g;

                AStarNode neighbor_node;
                neighbor_node.cell = neighbor;
                neighbor_node.g_cost = tentative_g;
                neighbor_node.f_cost = tentative_g + heuristic(neighbor, goal_cell, resolution) * heuristic_weight_;
                open_list.push(neighbor_node);
            }
        }
    }

    result.message = iterations >= max_iterations_ ? "Max iterations reached" : "No path found";
    result.iterations = iterations;
    return result;
}

} // namespace planner_engine
