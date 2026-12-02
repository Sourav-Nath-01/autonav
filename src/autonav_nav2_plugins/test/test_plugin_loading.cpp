// Proves pluginlib can actually instantiate both plugins through their declared names.
//
// This catches the classic silent failure mode: the code compiles, the library installs and
// plugins.xml looks right, but a typo in a class name, a mismatched base_class_type or a
// missing PLUGINLIB_EXPORT_CLASS means Nav2 only discovers it at runtime -- as a bringup
// that comes up "healthy" and then refuses to plan.

#include <gtest/gtest.h>

#include <memory>

#include <nav2_core/controller.hpp>
#include <nav2_core/global_planner.hpp>
#include <pluginlib/class_loader.hpp>

TEST(PluginLoading, AStarGlobalPlannerIsLoadable)
{
  pluginlib::ClassLoader<nav2_core::GlobalPlanner> loader(
    "nav2_core", "nav2_core::GlobalPlanner");
  ASSERT_TRUE(loader.isClassAvailable("autonav_nav2_plugins/AStarGlobalPlanner"))
    << "the planner is not declared in plugins.xml or the package is not indexed";

  nav2_core::GlobalPlanner::Ptr planner;
  ASSERT_NO_THROW(
    planner = loader.createSharedInstance("autonav_nav2_plugins/AStarGlobalPlanner"));
  EXPECT_NE(planner, nullptr);
}

TEST(PluginLoading, PurePursuitControllerIsLoadable)
{
  pluginlib::ClassLoader<nav2_core::Controller> loader("nav2_core", "nav2_core::Controller");
  ASSERT_TRUE(loader.isClassAvailable("autonav_nav2_plugins/PurePursuitController"))
    << "the controller is not declared in plugins.xml or the package is not indexed";

  nav2_core::Controller::Ptr controller;
  ASSERT_NO_THROW(
    controller = loader.createSharedInstance("autonav_nav2_plugins/PurePursuitController"));
  EXPECT_NE(controller, nullptr);

  // cancel() has a default implementation in the base class; confirm ours is reachable.
  EXPECT_TRUE(controller->cancel());
}
