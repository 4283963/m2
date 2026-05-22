#include "planner_engine/planner.h"
#include <algorithm>
#include <cmath>

namespace planner_engine {

PathPlanner::PathPlanner(PlannerType type, double resolution, double margin)
    : type_(type), grid_map_(resolution, margin) {
}

void PathPlanner::setBounds(const BoundingBox& bounds) {
    grid_map_.setBounds(bounds);
}

void PathPlanner::loadObstacles(const std::vector<Obstacle>& obstacles) {
    obstacles_ = obstacles;
    grid_map_.addObstacles(obstacles);
}

void PathPlanner::addObstacle(const Obstacle& obstacle) {
    obstacles_.push_back(obstacle);
    grid_map_.addObstacle(obstacle);
}

void PathPlanner::setHeuristicWeight(double weight) {
    astar_planner_.setHeuristicWeight(weight);
}

void PathPlanner::setMaxIterations(int max_iter) {
    astar_planner_.setMaxIterations(max_iter);
    dstar_planner_.setMaxIterations(max_iter);
    cbs_planner_.setMaxIterations(max_iter);
}

void PathPlanner::setSafetyDistance(double distance) {
    cbs_planner_.setSafetyDistance(distance);
}

PlanningResult PathPlanner::plan(const Vec3& start, const Vec3& goal) {
    has_plan_ = true;
    last_goal_ = goal;

    if (type_ == PlannerType::ASTAR) {
        return astar_planner_.plan(start, goal, grid_map_, obstacles_);
    } else {
        return dstar_planner_.plan(start, goal, grid_map_, obstacles_);
    }
}

PlanningResult PathPlanner::replan(const Vec3& current_start) {
    if (type_ == PlannerType::DSTAR) {
        return dstar_planner_.replan(current_start, grid_map_, obstacles_);
    }
    return plan(current_start, last_goal_);
}

MultiAgentResult PathPlanner::planMultiAgent(
    const std::vector<std::pair<Vec3, Vec3>>& agent_tasks,
    const std::vector<std::string>& agent_names) {

    MultiAgentResult result = cbs_planner_.plan(agent_tasks, agent_names, grid_map_, obstacles_);
    if (result.success) {
        last_multi_agent_paths_ = result.agent_paths;
    }
    return result;
}

std::vector<Waypoint> PathPlanner::emergencyReturn(
    const Vec3& current_position,
    const Vec3& home_position,
    int agent_id) {

    return cbs_planner_.emergencyReturn(
        current_position, home_position, grid_map_, obstacles_, last_multi_agent_paths_
    );
}

std::vector<Waypoint> PathPlanner::generateInspectionWaypoints(
    const Vec3& start,
    const std::vector<Vec3>& inspection_points,
    double hover_time,
    double inspection_speed) {

    std::vector<Waypoint> all_waypoints;

    Vec3 current_start = start;
    for (size_t i = 0; i < inspection_points.size(); ++i) {
        PlanningResult seg_result = plan(current_start, inspection_points[i]);

        if (!seg_result.success) {
            continue;
        }

        for (auto& wp : seg_result.waypoints) {
            wp.speed = inspection_speed;
            wp.is_waypoint = false;
            all_waypoints.push_back(wp);
        }

        if (!all_waypoints.empty()) {
            all_waypoints.back().is_waypoint = true;
            all_waypoints.back().action = "inspect";
            all_waypoints.back().speed = 0.0;
        }

        if (i < inspection_points.size() - 1) {
            current_start = inspection_points[i];
        }
    }

    return all_waypoints;
}

std::vector<Obstacle> PathPlanner::generateShelfObstacles(
    double warehouse_length,
    double warehouse_width,
    double warehouse_height,
    int num_rows,
    int num_cols,
    double shelf_height,
    double shelf_width,
    double aisle_width) {

    std::vector<Obstacle> shelves;

    double usable_length = warehouse_length - 2 * aisle_width;
    double usable_width = warehouse_width - 2 * aisle_width;

    double row_spacing = usable_length / num_rows;
    double col_spacing = (usable_width - num_cols * shelf_width) / (num_cols + 1);

    for (int r = 0; r < num_rows; ++r) {
        for (int c = 0; c < num_cols; ++c) {
            Obstacle shelf;
            shelf.id = "shelf_" + std::to_string(r) + "_" + std::to_string(c);
            shelf.type = "shelf";

            shelf.min.x = aisle_width + r * row_spacing;
            shelf.min.y = aisle_width + c * (shelf_width + col_spacing) + col_spacing;
            shelf.min.z = 0.0;

            shelf.max.x = shelf.min.x + (row_spacing - aisle_width);
            shelf.max.y = shelf.min.y + shelf_width;
            shelf.max.z = shelf_height;

            shelves.push_back(shelf);
        }
    }

    return shelves;
}

} // namespace planner_engine
