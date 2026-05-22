#include "planner_engine/grid_map.h"
#include <algorithm>

namespace planner_engine {

GridMap::GridMap(double resolution, double margin)
    : resolution_(std::max(resolution, 1e-6)), margin_(margin) {
}

void GridMap::setBounds(const BoundingBox& bounds) {
    bounds_ = bounds;
    updateSize();
}

void GridMap::addObstacle(const Obstacle& obstacle) {
    obstacles_.push_back(obstacle);
    markObstacleCells(obstacle);
}

void GridMap::addObstacles(const std::vector<Obstacle>& obstacles) {
    for (const auto& obs : obstacles) {
        addObstacle(obs);
    }
}

bool GridMap::isOccupied(const GridCell& cell) const {
    return occupied_cells_.find(cell) != occupied_cells_.end();
}

bool GridMap::isOccupiedWorld(const Vec3& pos) const {
    if (!inBoundsWorld(pos)) return true;
    return isOccupied(worldToGrid(pos));
}

GridCell GridMap::worldToGrid(const Vec3& pos) const {
    GridCell cell;
    cell.x = static_cast<int>((pos.x - bounds_.min.x) / resolution_);
    cell.y = static_cast<int>((pos.y - bounds_.min.y) / resolution_);
    cell.z = static_cast<int>((pos.z - bounds_.min.z) / resolution_);
    return cell;
}

Vec3 GridMap::gridToWorld(const GridCell& cell) const {
    return getCellCenterWorld(cell.x, cell.y, cell.z);
}

Vec3 GridMap::getCellCenterWorld(int gx, int gy, int gz) const {
    return {
        bounds_.min.x + (gx + 0.5) * resolution_,
        bounds_.min.y + (gy + 0.5) * resolution_,
        bounds_.min.z + (gz + 0.5) * resolution_
    };
}

std::vector<GridCell> GridMap::getNeighbors(const GridCell& cell, int step) const {
    std::vector<GridCell> neighbors;
    neighbors.reserve(26);

    for (int dx = -step; dx <= step; dx += step) {
        for (int dy = -step; dy <= step; dy += step) {
            for (int dz = -step; dz <= step; dz += step) {
                if (dx == 0 && dy == 0 && dz == 0) continue;
                GridCell neighbor;
                neighbor.x = cell.x + dx;
                neighbor.y = cell.y + dy;
                neighbor.z = cell.z + dz;
                if (inBounds(neighbor) && !isOccupied(neighbor)) {
                    neighbors.push_back(neighbor);
                }
            }
        }
    }
    return neighbors;
}

bool GridMap::inBounds(const GridCell& cell) const {
    return cell.x >= 0 && cell.x < size_x_ &&
           cell.y >= 0 && cell.y < size_y_ &&
           cell.z >= 0 && cell.z < size_z_;
}

bool GridMap::inBoundsWorld(const Vec3& pos) const {
    return pos.x >= bounds_.min.x && pos.x <= bounds_.max.x &&
           pos.y >= bounds_.min.y && pos.y <= bounds_.max.y &&
           pos.z >= bounds_.min.z && pos.z <= bounds_.max.z;
}

void GridMap::updateSize() {
    size_x_ = static_cast<int>((bounds_.max.x - bounds_.min.x) / resolution_);
    size_y_ = static_cast<int>((bounds_.max.y - bounds_.min.y) / resolution_);
    size_z_ = static_cast<int>((bounds_.max.z - bounds_.min.z) / resolution_);
    occupied_cells_.clear();
    for (const auto& obs : obstacles_) {
        markObstacleCells(obs);
    }
}

void GridMap::markObstacleCells(const Obstacle& obstacle) {
    Obstacle inflated = obstacle;
    inflated.min.x -= margin_;
    inflated.min.y -= margin_;
    inflated.min.z -= margin_;
    inflated.max.x += margin_;
    inflated.max.y += margin_;
    inflated.max.z += margin_;

    int min_gx = std::max(0, static_cast<int>((inflated.min.x - bounds_.min.x) / resolution_));
    int min_gy = std::max(0, static_cast<int>((inflated.min.y - bounds_.min.y) / resolution_));
    int min_gz = std::max(0, static_cast<int>((inflated.min.z - bounds_.min.z) / resolution_));
    int max_gx = std::min(size_x_, static_cast<int>((inflated.max.x - bounds_.min.x) / resolution_));
    int max_gy = std::min(size_y_, static_cast<int>((inflated.max.y - bounds_.min.y) / resolution_));
    int max_gz = std::min(size_z_, static_cast<int>((inflated.max.z - bounds_.min.z) / resolution_));

    for (int gx = min_gx; gx <= max_gx; ++gx) {
        for (int gy = min_gy; gy <= max_gy; ++gy) {
            for (int gz = min_gz; gz <= max_gz; ++gz) {
                GridCell cell;
                cell.x = gx;
                cell.y = gy;
                cell.z = gz;
                cell.occupied = true;
                occupied_cells_.insert(cell);
            }
        }
    }
}

} // namespace planner_engine
