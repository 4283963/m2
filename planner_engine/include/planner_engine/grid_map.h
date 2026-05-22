#pragma once

#include "planner_engine/types.h"
#include <vector>
#include <unordered_set>

namespace planner_engine {

class GridMap {
public:
    GridMap(double resolution = 0.1, double margin = 0.15);

    void setBounds(const BoundingBox& bounds);
    void addObstacle(const Obstacle& obstacle);
    void addObstacles(const std::vector<Obstacle>& obstacles);

    bool isOccupied(const GridCell& cell) const;
    bool isOccupiedWorld(const Vec3& pos) const;

    GridCell worldToGrid(const Vec3& pos) const;
    Vec3 gridToWorld(const GridCell& cell) const;

    Vec3 getCellCenterWorld(int gx, int gy, int gz) const;

    std::vector<GridCell> getNeighbors(const GridCell& cell, int step = 1) const;

    int getSizeX() const { return size_x_; }
    int getSizeY() const { return size_y_; }
    int getSizeZ() const { return size_z_; }
    double getResolution() const { return resolution_; }
    BoundingBox getBounds() const { return bounds_; }

    bool inBounds(const GridCell& cell) const;
    bool inBoundsWorld(const Vec3& pos) const;

private:
    double resolution_;
    double margin_;
    BoundingBox bounds_;
    int size_x_ = 0;
    int size_y_ = 0;
    int size_z_ = 0;
    std::unordered_set<GridCell, GridCellHash> occupied_cells_;
    std::vector<Obstacle> obstacles_;

    void updateSize();
    void markObstacleCells(const Obstacle& obstacle);
};

} // namespace planner_engine
