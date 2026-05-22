#pragma once

#include "planner_engine/types.h"
#include "planner_engine/grid_map.h"
#include "planner_engine/astar.h"
#include "planner_engine/dstar.h"
#include "planner_engine/cbs_planner.h"
#include <string>
#include <memory>

namespace planner_engine {

enum class PlannerType {
    ASTAR,
    DSTAR
};

class PathPlanner {
public:
    PathPlanner(PlannerType type = PlannerType::ASTAR,
                double resolution = 0.1,
                double margin = 0.15);

    void setPlannerType(PlannerType type) { type_ = type; }
    void setBounds(const BoundingBox& bounds);
    void loadObstacles(const std::vector<Obstacle>& obstacles);
    void addObstacle(const Obstacle& obstacle);

    void setHeuristicWeight(double weight);
    void setMaxIterations(int max_iter);
    void setSafetyDistance(double distance);

    PlanningResult plan(const Vec3& start, const Vec3& goal);

    PlanningResult replan(const Vec3& current_start);

    MultiAgentResult planMultiAgent(
        const std::vector<std::pair<Vec3, Vec3>>& agent_tasks,
        const std::vector<std::string>& agent_names);

    std::vector<Waypoint> emergencyReturn(
        const Vec3& current_position,
        const Vec3& home_position,
        int agent_id);

    const GridMap& getGridMap() const { return grid_map_; }
    BoundingBox getBounds() const { return grid_map_.getBounds(); }

    std::vector<Waypoint> generateInspectionWaypoints(
        const Vec3& start,
        const std::vector<Vec3>& inspection_points,
        double hover_time = 2.0,
        double inspection_speed = 0.5);

    std::vector<Obstacle> generateShelfObstacles(
        double warehouse_length,
        double warehouse_width,
        double warehouse_height,
        int num_rows,
        int num_cols,
        double shelf_height,
        double shelf_width,
        double aisle_width);

private:
    PlannerType type_;
    GridMap grid_map_;
    std::vector<Obstacle> obstacles_;
    AStarPlanner astar_planner_;
    DStarPlanner dstar_planner_;
    CBSPlanner cbs_planner_;
    std::vector<AgentPath> last_multi_agent_paths_;

    Vec3 last_goal_;
    bool has_plan_ = false;
};

} // namespace planner_engine
