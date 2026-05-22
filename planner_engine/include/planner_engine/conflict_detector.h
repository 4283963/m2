#pragma once

#include "planner_engine/types.h"
#include "planner_engine/grid_map.h"
#include <vector>
#include <optional>

namespace planner_engine {

class ConflictDetector {
public:
    ConflictDetector(double safety_distance = 1.5);

    std::optional<Conflict> findFirstConflict(
        const std::vector<AgentPath>& paths,
        const GridMap& grid_map) const;

    std::vector<Conflict> findAllConflicts(
        const std::vector<AgentPath>& paths,
        const GridMap& grid_map) const;

    bool hasConflictAtTimestep(
        const AgentPath& path1,
        const AgentPath& path2,
        int timestep,
        const GridMap& grid_map) const;

    void setSafetyDistance(double distance) { safety_distance_ = distance; }
    double getSafetyDistance() const { return safety_distance_; }

private:
    double safety_distance_;

    bool checkVertexConflict(
        const GridCell& cell1,
        const GridCell& cell2,
        double resolution) const;

    bool checkEdgeConflict(
        const GridCell& cell1a, const GridCell& cell1b,
        const GridCell& cell2a, const GridCell& cell2b,
        double resolution) const;

    double gridDistance(const GridCell& a, const GridCell& b) const;
};

} // namespace planner_engine
