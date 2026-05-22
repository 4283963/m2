#include <gtest/gtest.h>
#include "planner_engine/planner.h"

using namespace planner_engine;

class AStarPlannerTest : public ::testing::Test {
protected:
    void SetUp() override {
        planner_ = std::make_unique<PathPlanner>(PlannerType::ASTAR, 0.1, 0.15);

        BoundingBox bounds;
        bounds.min = {0.0, 0.0, 0.0};
        bounds.max = {10.0, 10.0, 3.0};
        planner_->setBounds(bounds);
    }

    std::unique_ptr<PathPlanner> planner_;
};

TEST_F(AStarPlannerTest, StraightLinePath) {
    Vec3 start(1.0, 5.0, 1.0);
    Vec3 goal(9.0, 5.0, 1.0);

    PlanningResult result = planner_->plan(start, goal);

    EXPECT_TRUE(result.success);
    EXPECT_GT(result.waypoints.size(), 2u);
    EXPECT_NEAR(result.total_distance, 8.0, 1.0);
}

TEST_F(AStarPlannerTest, PathAroundObstacle) {
    Obstacle wall;
    wall.id = "wall_1";
    wall.min = {4.0, 3.0, 0.0};
    wall.max = {6.0, 7.0, 3.0};
    planner_->loadObstacles({wall});

    Vec3 start(1.0, 5.0, 1.0);
    Vec3 goal(9.0, 5.0, 1.0);

    PlanningResult result = planner_->plan(start, goal);

    EXPECT_TRUE(result.success);
    EXPECT_GT(result.waypoints.size(), 2u);
    EXPECT_GT(result.total_distance, 8.0);
}

TEST_F(AStarPlannerTest, StartInObstacle) {
    Obstacle wall;
    wall.id = "wall_1";
    wall.min = {0.0, 0.0, 0.0};
    wall.max = {3.0, 3.0, 3.0};
    planner_->loadObstacles({wall});

    Vec3 start(1.0, 1.0, 1.0);
    Vec3 goal(8.0, 8.0, 1.0);

    PlanningResult result = planner_->plan(start, goal);

    EXPECT_FALSE(result.success);
}

TEST_F(AStarPlannerTest, GoalOutOfBounds) {
    Vec3 start(1.0, 5.0, 1.0);
    Vec3 goal(15.0, 5.0, 1.0);

    PlanningResult result = planner_->plan(start, goal);

    EXPECT_FALSE(result.success);
}

TEST_F(AStarPlannerTest, ShelfObstacleGeneration) {
    auto shelves = planner_->generateShelfObstacles(
        20.0, 15.0, 3.0,
        3, 4,
        2.5, 1.0,
        1.0
    );

    EXPECT_EQ(shelves.size(), 12u);
    for (const auto& shelf : shelves) {
        EXPECT_TRUE(shelf.min.x >= 0.0);
        EXPECT_TRUE(shelf.min.y >= 0.0);
        EXPECT_TRUE(shelf.max.x <= 20.0);
        EXPECT_TRUE(shelf.max.y <= 15.0);
    }
}

class DStarPlannerTest : public ::testing::Test {
protected:
    void SetUp() override {
        planner_ = std::make_unique<PathPlanner>(PlannerType::DSTAR, 0.1, 0.15);

        BoundingBox bounds;
        bounds.min = {0.0, 0.0, 0.0};
        bounds.max = {10.0, 10.0, 3.0};
        planner_->setBounds(bounds);
    }

    std::unique_ptr<PathPlanner> planner_;
};

TEST_F(DStarPlannerTest, BasicPath) {
    Vec3 start(1.0, 5.0, 1.0);
    Vec3 goal(9.0, 5.0, 1.0);

    PlanningResult result = planner_->plan(start, goal);

    EXPECT_TRUE(result.success);
    EXPECT_GT(result.waypoints.size(), 2u);
}

TEST_F(DStarPlannerTest, ReplanWithNewObstacle) {
    Vec3 start(1.0, 5.0, 1.0);
    Vec3 goal(9.0, 5.0, 1.0);

    PlanningResult result = planner_->plan(start, goal);
    EXPECT_TRUE(result.success);

    Obstacle new_wall;
    new_wall.id = "new_wall";
    new_wall.min = {4.0, 3.0, 0.0};
    new_wall.max = {6.0, 7.0, 3.0};
    planner_->addObstacle(new_wall);

    Vec3 mid_point(4.5, 5.0, 1.0);
    PlanningResult replan_result = planner_->replan(mid_point);

    EXPECT_TRUE(replan_result.success);
}

class GridMapTest : public ::testing::Test {
protected:
    void SetUp() override {
        grid_map_ = std::make_unique<GridMap>(0.1, 0.15);
        BoundingBox bounds;
        bounds.min = {0.0, 0.0, 0.0};
        bounds.max = {5.0, 5.0, 2.0};
        grid_map_->setBounds(bounds);
    }

    std::unique_ptr<GridMap> grid_map_;
};

TEST_F(GridMapTest, WorldToGridConversion) {
    Vec3 world_pos(2.5, 3.0, 1.0);
    GridCell cell = grid_map_->worldToGrid(world_pos);

    EXPECT_EQ(cell.x, 25);
    EXPECT_EQ(cell.y, 30);
    EXPECT_EQ(cell.z, 10);
}

TEST_F(GridMapTest, GridToWorldConversion) {
    GridCell cell{25, 30, 10};
    Vec3 world_pos = grid_map_->gridToWorld(cell);

    EXPECT_NEAR(world_pos.x, 2.55, 0.01);
    EXPECT_NEAR(world_pos.y, 3.05, 0.01);
    EXPECT_NEAR(world_pos.z, 1.05, 0.01);
}

TEST_F(GridMapTest, OccupiedCell) {
    Obstacle obs;
    obs.min = {1.0, 1.0, 0.0};
    obs.max = {2.0, 2.0, 1.0};
    grid_map_->addObstacle(obs);

    EXPECT_TRUE(grid_map_->isOccupiedWorld({1.5, 1.5, 0.5}));
    EXPECT_FALSE(grid_map_->isOccupiedWorld({3.0, 3.0, 0.5}));
}

int main(int argc, char **argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
