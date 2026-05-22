#include "planner_engine/planner.h"
#include <iostream>
#include <chrono>

using namespace planner_engine;

int main() {
    std::cout << "=== Warehouse Drone Path Planner ===" << std::endl;

    PathPlanner planner(PlannerType::ASTAR, 0.1, 0.15);
    planner.setMaxIterations(200000);
    planner.setHeuristicWeight(1.2);

    BoundingBox bounds;
    bounds.min = {0.0, 0.0, 0.0};
    bounds.max = {30.0, 20.0, 5.0};
    planner.setBounds(bounds);

    std::cout << "[CONFIG] Warehouse bounds: "
              << "[" << bounds.min.x << "," << bounds.min.y << "," << bounds.min.z << "] - "
              << "[" << bounds.max.x << "," << bounds.max.y << "," << bounds.max.z << "]"
              << std::endl;

    auto shelves = planner.generateShelfObstacles(
        30.0, 20.0, 5.0,
        5, 6,
        3.0, 1.5,
        1.5
    );

    planner.loadObstacles(shelves);
    std::cout << "[CONFIG] Generated " << shelves.size() << " shelves" << std::endl;

    Vec3 start(1.0, 1.0, 2.0);
    Vec3 goal(28.0, 18.0, 2.0);

    std::cout << "[PLAN] Start: (" << start.x << "," << start.y << "," << start.z << ")" << std::endl;
    std::cout << "[PLAN] Goal:  (" << goal.x << "," << goal.y << "," << goal.z << ")" << std::endl;

    auto t1 = std::chrono::high_resolution_clock::now();
    PlanningResult result = planner.plan(start, goal);
    auto t2 = std::chrono::high_resolution_clock::now();

    double ms = std::chrono::duration<double, std::milli>(t2 - t1).count();

    if (result.success) {
        std::cout << "[OK] Path found!" << std::endl;
        std::cout << "  Waypoints: " << result.waypoints.size() << std::endl;
        std::cout << "  Distance: " << result.total_distance << " m" << std::endl;
        std::cout << "  Est. time: " << result.total_time << " s" << std::endl;
        std::cout << "  Iterations: " << result.iterations << std::endl;
        std::cout << "  Compute time: " << ms << " ms" << std::endl;

        std::cout << "\n[WAYPOINTS] (first 10):" << std::endl;
        for (size_t i = 0; i < std::min(result.waypoints.size(), size_t(10)); ++i) {
            const auto& wp = result.waypoints[i];
            std::cout << "  #" << i << " (" << wp.position.x << ", "
                      << wp.position.y << ", " << wp.position.z
                      << ") yaw=" << wp.yaw << std::endl;
        }
    } else {
        std::cout << "[FAIL] " << result.message << std::endl;
    }

    std::cout << "\n=== Multi-point Inspection Mode ===" << std::endl;

    std::vector<Vec3> inspection_points = {
        {8.0, 5.0, 2.0},
        {15.0, 10.0, 2.0},
        {22.0, 15.0, 2.0},
        {28.0, 18.0, 2.0}
    };

    auto inspect_waypoints = planner.generateInspectionWaypoints(start, inspection_points, 2.0, 1.0);
    std::cout << "[OK] Generated " << inspect_waypoints.size() << " inspection waypoints" << std::endl;

    return 0;
}
