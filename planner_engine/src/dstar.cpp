#include "planner_engine/dstar.h"
#include <algorithm>
#include <cmath>
#include <limits>

namespace planner_engine {

DStarPlanner::DStarPlanner() = default;

void DStarPlanner::initialize() {
    nodes_.clear();
    open_list_.clear();

    DStarNode goal_node;
    goal_node.cell = goal_cell_;
    goal_node.g = std::numeric_limits<double>::infinity();
    goal_node.rhs = 0.0;
    nodes_[goal_cell_] = goal_node;

    DStarNode start_node;
    start_node.cell = start_cell_;
    start_node.g = std::numeric_limits<double>::infinity();
    start_node.rhs = std::numeric_limits<double>::infinity();
    nodes_[start_cell_] = start_node;
}

double DStarPlanner::calculateKey(const GridCell& cell, const GridCell& start) const {
    auto it = nodes_.find(cell);
    double g = (it != nodes_.end()) ? it->second.g : std::numeric_limits<double>::infinity();
    double rhs = (it != nodes_.end()) ? it->second.rhs : std::numeric_limits<double>::infinity();

    int dx = std::abs(cell.x - start.x);
    int dy = std::abs(cell.y - start.y);
    int dz = std::abs(cell.z - start.z);
    double h = std::sqrt(dx * dx + dy * dy + dz * dz) * current_grid_map_.getResolution();

    return std::min(g, rhs) + h;
}

double DStarPlanner::cost(const GridCell& a, const GridCell& b) const {
    if (current_grid_map_.isOccupied(b)) {
        return std::numeric_limits<double>::infinity();
    }
    int dx = std::abs(a.x - b.x);
    int dy = std::abs(a.y - b.y);
    int dz = std::abs(a.z - b.z);
    return std::sqrt(dx * dx + dy * dy + dz * dz) * current_grid_map_.getResolution();
}

DStarNode& DStarPlanner::getNode(const GridCell& cell) {
    if (nodes_.find(cell) == nodes_.end()) {
        DStarNode node;
        node.cell = cell;
        node.g = std::numeric_limits<double>::infinity();
        node.rhs = std::numeric_limits<double>::infinity();
        nodes_[cell] = node;
    }
    return nodes_[cell];
}

void DStarPlanner::updateVertex(const GridCell& cell) {
    auto& node = getNode(cell);

    if (cell != goal_cell_) {
        double min_rhs = std::numeric_limits<double>::infinity();
        auto neighbors = current_grid_map_.getNeighbors(cell);
        for (const auto& neighbor : neighbors) {
            auto& nb_node = getNode(neighbor);
            double c = cost(cell, neighbor);
            double val = nb_node.g + c;
            if (val < min_rhs) {
                min_rhs = val;
            }
        }
        node.rhs = min_rhs;
    }

    for (auto it = open_list_.begin(); it != open_list_.end(); ++it) {
        if (it->cell == cell) {
            open_list_.erase(it);
            break;
        }
    }

    if (std::abs(node.g - node.rhs) > 1e-6) {
        node.key1 = calculateKey(cell, start_cell_);
        node.key2 = std::min(node.g, node.rhs);
        open_list_.insert(node);
    }
}

void DStarPlanner::computeShortestPath(const GridCell& start) {
    start_cell_ = start;

    int iterations = 0;
    while (!open_list_.empty() && iterations < max_iterations_) {
        iterations++;
        DStarNode top = *open_list_.begin();
        open_list_.erase(open_list_.begin());

        auto& node = getNode(top.cell);

        if (node.g > node.rhs) {
            node.g = node.rhs;
        } else {
            node.g = std::numeric_limits<double>::infinity();
            updateVertex(node.cell);
        }

        auto neighbors = current_grid_map_.getNeighbors(node.cell);
        for (const auto& neighbor : neighbors) {
            updateVertex(neighbor);
        }

        auto& start_node = getNode(start_cell_);
        if (std::abs(start_node.g - start_node.rhs) < 1e-6 &&
            start_node.g != std::numeric_limits<double>::infinity()) {
            break;
        }
    }
}

std::vector<GridCell> DStarPlanner::extractPath(const GridCell& start, const GridCell& goal) const {
    std::vector<GridCell> path;
    GridCell current = start;

    int max_steps = 100000;
    int steps = 0;

    while (!(current == goal) && steps < max_steps) {
        steps++;
        path.push_back(current);

        double min_cost = std::numeric_limits<double>::infinity();
        GridCell next = current;

        auto neighbors = current_grid_map_.getNeighbors(current);
        for (const auto& neighbor : neighbors) {
            auto it = nodes_.find(neighbor);
            if (it == nodes_.end()) continue;

            int dx = std::abs(current.x - neighbor.x);
            int dy = std::abs(current.y - neighbor.y);
            int dz = std::abs(current.z - neighbor.z);
            double step_cost = std::sqrt(dx * dx + dy * dy + dz * dz) * current_grid_map_.getResolution();

            double total = it->second.g + step_cost;
            if (total < min_cost) {
                min_cost = total;
                next = neighbor;
            }
        }

        if (next == current) break;
        current = next;
    }

    path.push_back(goal);
    return path;
}

PlanningResult DStarPlanner::plan(const Vec3& start,
                                   const Vec3& goal,
                                   const GridMap& grid_map,
                                   const std::vector<Obstacle>& obstacles) {
    PlanningResult result;

    current_grid_map_ = grid_map;
    current_obstacles_ = obstacles;

    start_cell_ = grid_map.worldToGrid(start);
    goal_cell_ = grid_map.worldToGrid(goal);

    if (!grid_map.inBounds(start_cell_)) {
        result.message = "Start position out of bounds";
        return result;
    }
    if (!grid_map.inBounds(goal_cell_)) {
        result.message = "Goal position out of bounds";
        return result;
    }

    initialize();
    updateVertex(goal_cell_);
    computeShortestPath(start_cell_);

    auto& start_node = getNode(start_cell_);
    if (start_node.g == std::numeric_limits<double>::infinity()) {
        result.message = "No path found";
        return result;
    }

    std::vector<GridCell> grid_path = extractPath(start_cell_, goal_cell_);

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
            wp.yaw = std::atan2(next.y - curr.y, next.x - curr.x);
        }
        result.waypoints.push_back(wp);
    }

    result.success = true;
    result.total_distance = total_distance;
    result.total_time = total_distance / 1.5;
    result.message = "Path found successfully";
    return result;
}

PlanningResult DStarPlanner::replan(const Vec3& current_start,
                                     const GridMap& grid_map,
                                     const std::vector<Obstacle>& new_obstacles) {
    PlanningResult result;

    current_grid_map_ = grid_map;

    for (const auto& obs : new_obstacles) {
        bool found = false;
        for (auto& existing : current_obstacles_) {
            if (existing.id == obs.id) {
                existing = obs;
                found = true;
                break;
            }
        }
        if (!found) {
            current_obstacles_.push_back(obs);
        }
    }

    return plan(current_start,
                grid_map.gridToWorld(goal_cell_),
                grid_map,
                current_obstacles_);
}

void DStarPlanner::updateObstacles(const std::vector<Obstacle>& obstacles) {
    current_obstacles_ = obstacles;
}

} // namespace planner_engine
