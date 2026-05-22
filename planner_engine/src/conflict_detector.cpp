#include "planner_engine/conflict_detector.h"
#include <algorithm>
#include <cmath>

namespace planner_engine {

ConflictDetector::ConflictDetector(double safety_distance)
    : safety_distance_(safety_distance) {
}

double ConflictDetector::gridDistance(const GridCell& a, const GridCell& b) const {
    int dx = a.x - b.x;
    int dy = a.y - b.y;
    int dz = a.z - b.z;
    return std::sqrt(dx * dx + dy * dy + dz * dz);
}

bool ConflictDetector::checkVertexConflict(
    const GridCell& cell1,
    const GridCell& cell2,
    double resolution) const {
    
    double safe_cells = safety_distance_ / std::max(resolution, 1e-6);
    double dist = gridDistance(cell1, cell2);
    return dist < safe_cells;
}

bool ConflictDetector::checkEdgeConflict(
    const GridCell& cell1a, const GridCell& cell1b,
    const GridCell& cell2a, const GridCell& cell2b,
    double resolution) const {
    
    double safe_cells = safety_distance_ / std::max(resolution, 1e-6);
    
    double d1 = gridDistance(cell1a, cell2b);
    double d2 = gridDistance(cell1b, cell2a);
    return d1 < safe_cells || d2 < safe_cells;
}

std::optional<Conflict> ConflictDetector::findFirstConflict(
    const std::vector<AgentPath>& paths,
    const GridMap& grid_map) const {
    
    if (paths.size() < 2) return std::nullopt;

    int max_len = 0;
    for (const auto& path : paths) {
        max_len = std::max(max_len, static_cast<int>(path.states.size()));
    }

    double resolution = grid_map.getResolution();

    for (int t = 0; t < max_len; ++t) {
        for (size_t i = 0; i < paths.size(); ++i) {
            if (t >= static_cast<int>(paths[i].states.size())) continue;
            
            for (size_t j = i + 1; j < paths.size(); ++j) {
                if (t >= static_cast<int>(paths[j].states.size())) continue;

                const auto& cell_i = paths[i].states[t].cell;
                const auto& cell_j = paths[j].states[t].cell;

                if (checkVertexConflict(cell_i, cell_j, resolution)) {
                    Conflict conflict;
                    conflict.agent1_id = paths[i].agent_id;
                    conflict.agent2_id = paths[j].agent_id;
                    conflict.cell1 = cell_i;
                    conflict.cell2 = cell_j;
                    conflict.timestep = t;
                    conflict.type = Conflict::VERTEX;
                    return conflict;
                }

                if (t > 0) {
                    if (t - 1 < static_cast<int>(paths[i].states.size()) &&
                        t - 1 < static_cast<int>(paths[j].states.size())) {
                        
                        const auto& cell_i_prev = paths[i].states[t - 1].cell;
                        const auto& cell_j_prev = paths[j].states[t - 1].cell;

                        if (checkEdgeConflict(cell_i_prev, cell_i,
                                               cell_j_prev, cell_j,
                                               resolution)) {
                            Conflict conflict;
                            conflict.agent1_id = paths[i].agent_id;
                            conflict.agent2_id = paths[j].agent_id;
                            conflict.cell1 = cell_i;
                            conflict.cell2 = cell_j;
                            conflict.timestep = t;
                            conflict.type = Conflict::EDGE;
                            return conflict;
                        }
                    }
                }
            }
        }
    }

    return std::nullopt;
}

std::vector<Conflict> ConflictDetector::findAllConflicts(
    const std::vector<AgentPath>& paths,
    const GridMap& grid_map) const {
    
    std::vector<Conflict> conflicts;
    
    if (paths.size() < 2) return conflicts;

    int max_len = 0;
    for (const auto& path : paths) {
        max_len = std::max(max_len, static_cast<int>(path.states.size()));
    }

    double resolution = grid_map.getResolution();

    for (int t = 0; t < max_len; ++t) {
        for (size_t i = 0; i < paths.size(); ++i) {
            if (t >= static_cast<int>(paths[i].states.size())) continue;
            
            for (size_t j = i + 1; j < paths.size(); ++j) {
                if (t >= static_cast<int>(paths[j].states.size())) continue;

                const auto& cell_i = paths[i].states[t].cell;
                const auto& cell_j = paths[j].states[t].cell;

                if (checkVertexConflict(cell_i, cell_j, resolution)) {
                    Conflict conflict;
                    conflict.agent1_id = paths[i].agent_id;
                    conflict.agent2_id = paths[j].agent_id;
                    conflict.cell1 = cell_i;
                    conflict.cell2 = cell_j;
                    conflict.timestep = t;
                    conflict.type = Conflict::VERTEX;
                    conflicts.push_back(conflict);
                }

                if (t > 0) {
                    if (t - 1 < static_cast<int>(paths[i].states.size()) &&
                        t - 1 < static_cast<int>(paths[j].states.size())) {
                        
                        const auto& cell_i_prev = paths[i].states[t - 1].cell;
                        const auto& cell_j_prev = paths[j].states[t - 1].cell;

                        if (checkEdgeConflict(cell_i_prev, cell_i,
                                               cell_j_prev, cell_j,
                                               resolution)) {
                            Conflict conflict;
                            conflict.agent1_id = paths[i].agent_id;
                            conflict.agent2_id = paths[j].agent_id;
                            conflict.cell1 = cell_i;
                            conflict.cell2 = cell_j;
                            conflict.timestep = t;
                            conflict.type = Conflict::EDGE;
                            conflicts.push_back(conflict);
                        }
                    }
                }
            }
        }
    }

    return conflicts;
}

bool ConflictDetector::hasConflictAtTimestep(
    const AgentPath& path1,
    const AgentPath& path2,
    int timestep,
    const GridMap& grid_map) const {
    
    if (timestep >= static_cast<int>(path1.states.size()) ||
        timestep >= static_cast<int>(path2.states.size())) {
        return false;
    }

    double resolution = grid_map.getResolution();
    return checkVertexConflict(
        path1.states[timestep].cell,
        path2.states[timestep].cell,
        resolution
    );
}

} // namespace planner_engine
