#include "planner_engine/cbs_planner.h"
#include <algorithm>
#include <cmath>

namespace planner_engine {

CBSPlanner::CBSPlanner()
    : conflict_detector_(safety_distance_) {
}

AgentPath CBSPlanner::planSingleAgent(
    int agent_id,
    const Vec3& start,
    const Vec3& goal,
    const std::vector<Constraint>& constraints,
    const GridMap& grid_map,
    const std::vector<Obstacle>& obstacles) {

    AgentPath path;
    path.agent_id = agent_id;
    path.start_pos = start;
    path.goal_pos = goal;

    GridCell start_cell = grid_map.worldToGrid(start);
    GridCell goal_cell = grid_map.worldToGrid(goal);

    if (!grid_map.inBounds(start_cell) || !grid_map.inBounds(goal_cell)) {
        return path;
    }

    struct State {
        GridCell cell;
        int timestep;
        double g_cost;
        double f_cost;
        GridCell parent;
        bool has_parent;

        bool operator>(const State& other) const {
            return f_cost > other.f_cost;
        }
    };

    struct StateHash {
        size_t operator()(const std::pair<GridCell, int>& key) const {
            size_t h1 = GridCellHash{}(key.first);
            size_t h2 = std::hash<int>{}(key.second);
            return h1 ^ (h2 << 1);
        }
    };

    std::priority_queue<State, std::vector<State>, std::greater<State>> open_list;
    std::unordered_map<std::pair<GridCell, int>, State, StateHash> all_states;

    auto is_constrained = [&](const GridCell& cell, int timestep) -> bool {
        for (const auto& constraint : constraints) {
            if (constraint.timestep == timestep && constraint.cell == cell) {
                return true;
            }
        }
        return false;
    };

    double resolution = grid_map.getResolution();

    State start_state;
    start_state.cell = start_cell;
    start_state.timestep = 0;
    start_state.g_cost = 0.0;
    start_state.f_cost = low_level_planner_.heuristic(start_cell, goal_cell, resolution) * heuristic_weight_;
    start_state.has_parent = false;

    open_list.push(start_state);
    all_states[{start_cell, 0}] = start_state;

    int iterations = 0;
    const int max_low_iter = 50000;

    while (!open_list.empty() && iterations < max_low_iter) {
        iterations++;
        State current = open_list.top();
        open_list.pop();

        if (current.cell == goal_cell) {
            std::vector<GridCell> cells;
            std::vector<int> timesteps;

            State curr = current;
            while (curr.has_parent) {
                cells.push_back(curr.cell);
                timesteps.push_back(curr.timestep);
                auto it = all_states.find({curr.parent, curr.timestep - 1});
                if (it != all_states.end()) {
                    curr = it->second;
                } else {
                    break;
                }
            }
            cells.push_back(curr.cell);
            timesteps.push_back(curr.timestep);

            std::reverse(cells.begin(), cells.end());
            std::reverse(timesteps.begin(), timesteps.end());

            double total_dist = 0.0;
            for (size_t i = 0; i < cells.size(); ++i) {
                AgentState as;
                as.cell = cells[i];
                as.timestep = timesteps[i];
                path.states.push_back(as);

                if (i > 0) {
                    total_dist += resolution * std::sqrt(
                        std::pow(cells[i].x - cells[i-1].x, 2) +
                        std::pow(cells[i].y - cells[i-1].y, 2) +
                        std::pow(cells[i].z - cells[i-1].z, 2)
                    );
                }
            }

            path.total_distance = total_dist;
            path.total_time = timesteps.back() * resolution / 1.5;
            break;
        }

        auto neighbors = grid_map.getNeighbors(current.cell);
        for (const auto& neighbor : neighbors) {
            if (is_constrained(neighbor, current.timestep + 1)) {
                continue;
            }

            double step_cost = resolution * std::sqrt(
                std::pow(neighbor.x - current.cell.x, 2) +
                std::pow(neighbor.y - current.cell.y, 2) +
                std::pow(neighbor.z - current.cell.z, 2)
            );

            double tentative_g = current.g_cost + step_cost;

            auto key = std::make_pair(neighbor, current.timestep + 1);
            auto it = all_states.find(key);

            if (it == all_states.end() || tentative_g < it->second.g_cost) {
                State next;
                next.cell = neighbor;
                next.timestep = current.timestep + 1;
                next.g_cost = tentative_g;
                next.f_cost = tentative_g + low_level_planner_.heuristic(neighbor, goal_cell, resolution) * heuristic_weight_;
                next.parent = current.cell;
                next.has_parent = true;

                all_states[key] = next;
                open_list.push(next);
            }
        }

        State wait;
        wait.cell = current.cell;
        wait.timestep = current.timestep + 1;
        wait.g_cost = current.g_cost + resolution;
        wait.f_cost = wait.g_cost + low_level_planner_.heuristic(current.cell, goal_cell, resolution) * heuristic_weight_;
        wait.parent = current.cell;
        wait.has_parent = true;

        if (!is_constrained(current.cell, wait.timestep)) {
            auto key = std::make_pair(current.cell, wait.timestep);
            auto it = all_states.find(key);
            if (it == all_states.end() || wait.g_cost < it->second.g_cost) {
                all_states[key] = wait;
                open_list.push(wait);
            }
        }
    }

    return path;
}

std::vector<Waypoint> CBSPlanner::convertToWaypoints(
    const AgentPath& path,
    const GridMap& grid_map) {

    std::vector<Waypoint> waypoints;
    for (size_t i = 0; i < path.states.size(); ++i) {
        Waypoint wp;
        wp.position = grid_map.gridToWorld(path.states[i].cell);
        if (i < path.states.size() - 1) {
            const Vec3& curr = wp.position;
            const Vec3& next = grid_map.gridToWorld(path.states[i + 1].cell);
            double dx = next.x - curr.x;
            double dy = next.y - curr.y;
            wp.yaw = std::atan2(dy, dx);
        }
        waypoints.push_back(wp);
    }
    return waypoints;
}

double CBSPlanner::computeCost(const std::vector<AgentPath>& paths) const {
    double max_time = 0.0;
    for (const auto& path : paths) {
        max_time = std::max(max_time, path.total_time);
    }
    return max_time;
}

MultiAgentResult CBSPlanner::plan(
    const std::vector<std::pair<Vec3, Vec3>>& agent_tasks,
    const std::vector<std::string>& agent_names,
    const GridMap& grid_map,
    const std::vector<Obstacle>& obstacles) {

    MultiAgentResult result;

    int num_agents = static_cast<int>(agent_tasks.size());
    if (num_agents == 0) {
        result.message = "No agents specified";
        return result;
    }

    struct CBSNode {
        std::vector<AgentPath> paths;
        std::vector<std::vector<Constraint>> agent_constraints;
        double cost;

        bool operator>(const CBSNode& other) const {
            return cost > other.cost;
        }
    };

    std::priority_queue<CBSNode, std::vector<CBSNode>, std::greater<CBSNode>> open_list;

    CBSNode root;
    root.agent_constraints.resize(num_agents);

    for (int i = 0; i < num_agents; ++i) {
        AgentPath path = planSingleAgent(
            i, agent_tasks[i].first, agent_tasks[i].second,
            root.agent_constraints[i], grid_map, obstacles
        );
        if (path.states.empty()) {
            result.message = "Agent " + std::to_string(i) + " could not find path";
            return result;
        }
        path.agent_name = agent_names[i];
        root.paths.push_back(path);
    }
    root.cost = computeCost(root.paths);
    open_list.push(root);

    int iterations = 0;

    while (!open_list.empty() && iterations < max_iterations_) {
        iterations++;

        CBSNode current = open_list.top();
        open_list.pop();

        auto conflict = conflict_detector_.findFirstConflict(current.paths, grid_map);
        if (!conflict.has_value()) {
            result.success = true;
            result.message = "Conflict-free paths found";
            result.agent_paths = current.paths;
            result.cbs_iterations = iterations;

            double max_makespan = 0.0;
            for (const auto& path : current.paths) {
                max_makespan = std::max(max_makespan, path.total_time);
                result.agent_waypoints.push_back(convertToWaypoints(path, grid_map));
            }
            result.makespan = max_makespan;
            return result;
        }

        result.conflicts_resolved++;

        for (int agent_idx : {conflict->agent1_id, conflict->agent2_id}) {
            if (agent_idx < 0 || agent_idx >= num_agents) continue;

            CBSNode child = current;

            Constraint new_constraint;
            new_constraint.agent_id = agent_idx;
            new_constraint.cell = (agent_idx == conflict->agent1_id) ? conflict->cell1 : conflict->cell2;
            new_constraint.timestep = conflict->timestep;
            new_constraint.is_vertex = true;

            child.agent_constraints[agent_idx].push_back(new_constraint);

            AgentPath new_path = planSingleAgent(
                agent_idx,
                agent_tasks[agent_idx].first,
                agent_tasks[agent_idx].second,
                child.agent_constraints[agent_idx],
                grid_map,
                obstacles
            );

            if (!new_path.states.empty()) {
                new_path.agent_id = agent_idx;
                new_path.agent_name = agent_names[agent_idx];
                child.paths[agent_idx] = new_path;
                child.cost = computeCost(child.paths);
                open_list.push(child);
            }
        }
    }

    result.message = "CBS max iterations reached";
    result.cbs_iterations = iterations;
    return result;
}

MultiAgentResult CBSPlanner::planWithDynamicReplan(
    const std::vector<std::pair<Vec3, Vec3>>& agent_tasks,
    const std::vector<std::string>& agent_names,
    const std::vector<Vec3>& current_positions,
    const GridMap& grid_map,
    const std::vector<Obstacle>& obstacles) {

    std::vector<std::pair<Vec3, Vec3>> updated_tasks;
    for (size_t i = 0; i < agent_tasks.size(); ++i) {
        Vec3 start = (i < current_positions.size()) ? current_positions[i] : agent_tasks[i].first;
        updated_tasks.push_back({start, agent_tasks[i].second});
    }

    return plan(updated_tasks, agent_names, grid_map, obstacles);
}

std::vector<Waypoint> CBSPlanner::emergencyReturn(
    const Vec3& current_position,
    const Vec3& home_position,
    const GridMap& grid_map,
    const std::vector<Obstacle>& obstacles,
    const std::vector<AgentPath>& other_agent_paths) {

    (void)other_agent_paths;

    PlanningResult result = low_level_planner_.plan(
        current_position, home_position, grid_map, obstacles
    );

    if (result.success) {
        for (auto& wp : result.waypoints) {
            wp.speed = 3.0;
            wp.action = "emergency_return";
        }
    }

    return result.waypoints;
}

} // namespace planner_engine
