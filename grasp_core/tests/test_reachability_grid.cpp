#include <gtest/gtest.h>

#include <cmath>
#include <sstream>

#include "grasp_core/reachability_grid.hpp"

using namespace grasp_core;

TEST(ReachabilityGrid, DefaultGridMatchesThePost) {
  const GridSpec g = default_grid();
  EXPECT_EQ(g.x.count(), 5u);   // 0.20 .. 0.40
  EXPECT_EQ(g.y.count(), 11u);  // -0.30 .. 0.20
  EXPECT_EQ(g.z.count(), 9u);   // 0.10 .. 0.50
  EXPECT_EQ(g.size(), 495u);
  const auto pts = g.points();
  ASSERT_EQ(pts.size(), 495u);
  EXPECT_NEAR(pts.front().x, 0.20, 1e-12);
  EXPECT_NEAR(pts.front().y, -0.30, 1e-12);
  EXPECT_NEAR(pts.back().x, 0.40, 1e-12);
  EXPECT_NEAR(pts.back().y, 0.20, 1e-12);
  EXPECT_NEAR(pts.back().z, 0.50, 1e-12);
}

TEST(ReachabilityGrid, RangeCountIsRobustToRounding) {
  EXPECT_EQ((Range{0.0, 0.3, 0.1}).count(), 4u);  // 0.3/0.1 = 2.9999999999999996
  EXPECT_EQ((Range{0.0, 0.0, 0.1}).count(), 1u);
  EXPECT_EQ((Range{1.0, 0.0, 0.1}).count(), 0u);
  EXPECT_EQ((Range{0.0, 1.0, 0.0}).count(), 0u);
}

TEST(ReachabilityGrid, RunsThePlannerAtEveryCellAndFindsTheSuccessBox) {
  const GridSpec g = default_grid();
  std::size_t calls = 0;
  // Stand-in planner: succeeds inside a box, fails with a named stage elsewhere.
  auto planner = [&](const Point3& p) {
    ++calls;
    const bool inside = p.x <= 0.35 + 1e-9 && p.y <= 0.15 + 1e-9 && p.z >= 0.15 - 1e-9 && p.z <= 0.40 + 1e-9;
    return inside ? PlanOutcome{true, ""} : PlanOutcome{false, "grasp pose IK"};
  };
  std::size_t last_done = 0;
  const auto cells = run_grid(g, planner, [&](std::size_t done, std::size_t total, const CellResult&) {
    EXPECT_EQ(total, 495u);
    last_done = done;
  });
  EXPECT_EQ(calls, 495u);
  EXPECT_EQ(last_done, 495u);
  EXPECT_EQ(success_count(cells), 4u * 10u * 6u);

  const auto box = success_bounds(cells);
  ASSERT_TRUE(box.has_value());
  EXPECT_NEAR(box->min.x, 0.20, 1e-9);
  EXPECT_NEAR(box->max.x, 0.35, 1e-9);
  EXPECT_NEAR(box->min.y, -0.30, 1e-9);
  EXPECT_NEAR(box->max.y, 0.15, 1e-9);
  EXPECT_NEAR(box->min.z, 0.15, 1e-9);
  EXPECT_NEAR(box->max.z, 0.40, 1e-9);
}

TEST(ReachabilityGrid, NoSuccessMeansNoBox) {
  const auto cells = run_grid(GridSpec{{0, 0.1, 0.05}, {0, 0, 1}, {0, 0, 1}},
                              [](const Point3&) { return PlanOutcome{false, "approach"}; });
  EXPECT_EQ(cells.size(), 3u);
  EXPECT_FALSE(success_bounds(cells).has_value());
}

TEST(ReachabilityGrid, CsvHasHeaderAndOneRowPerCell) {
  const auto cells = run_grid(GridSpec{{0, 0.05, 0.05}, {0, 0, 1}, {0, 0, 1}}, [](const Point3& p) {
    return p.x > 0.01 ? PlanOutcome{true, ""} : PlanOutcome{false, "lift"};
  });
  std::ostringstream os;
  write_csv(os, cells);
  EXPECT_EQ(os.str(), "x,y,z,success,failed_stage\n0,0,0,0,lift\n0.05,0,0,1,\n");
}
