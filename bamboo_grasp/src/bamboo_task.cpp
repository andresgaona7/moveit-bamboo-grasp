#include "bamboo_grasp/bamboo_task.hpp"

#include <cmath>
#include <utility>
#include <type_traits>

#include <Eigen/Geometry>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/vector3_stamped.hpp>
#include <moveit/planning_scene/planning_scene.hpp>
#include <moveit/task_constructor/container.h>
#include <moveit/task_constructor/stages.h>
#include <shape_msgs/msg/solid_primitive.hpp>

namespace mtc = moveit::task_constructor;

namespace bamboo_grasp {

moveit_msgs::msg::CollisionObject make_bamboo(const TaskSettings& s, double x, double y, double z) {
  moveit_msgs::msg::CollisionObject obj;
  obj.id = s.object_id;
  obj.header.frame_id = s.world_frame;
  shape_msgs::msg::SolidPrimitive cyl;
  cyl.type = shape_msgs::msg::SolidPrimitive::CYLINDER;
  cyl.dimensions = {s.bamboo_length, s.bamboo_radius};  // height, radius
  obj.primitives.push_back(cyl);
  geometry_msgs::msg::Pose pose;
  pose.position.x = x;
  pose.position.y = y;
  pose.position.z = z;
  pose.orientation.w = 1.0;  // cylinder axis = world z: the bamboo stands upright
  obj.pose = pose;
  obj.operation = moveit_msgs::msg::CollisionObject::ADD;
  return obj;
}

namespace {

// Grasp generator + IK for one palm orientation. The grasp poses are sampled
// around the bamboo's axis; `palm_roll` turns the hand about its approach axis
// (0 = palm one way, pi = flipped).
mtc::Stage::pointer grasp_ik(const TaskSettings& s, mtc::Stage* monitored, double palm_roll,
                             const std::string& name) {
  auto gen = std::make_unique<mtc::stages::GenerateGraspPose>("generate grasp pose");
  gen->properties().configureInitFrom(mtc::Stage::PARENT);
  gen->properties().set("marker_ns", "grasp_pose");
  gen->setPreGraspPose("open");
  gen->setObject(s.object_id);
  gen->setAngleDelta(2.0 * M_PI / s.grasp_angles);
  gen->setMonitoredStage(monitored);

  // The tool point sits on the bamboo's axis with the hand's x axis pointing
  // through it and its z axis along the bamboo.
  Eigen::Isometry3d grasp_frame = Eigen::Isometry3d::Identity();
  grasp_frame.linear() = Eigen::AngleAxisd(palm_roll, Eigen::Vector3d::UnitX()).toRotationMatrix();

  auto ik = std::make_unique<mtc::stages::ComputeIK>(name, std::move(gen));
  ik->setMaxIKSolutions(static_cast<uint32_t>(s.max_ik_solutions));
  ik->setMinSolutionDistance(s.min_ik_solution_distance);  // drops near-duplicate solutions
  ik->setIKFrame(grasp_frame, s.hand_frame);
  ik->properties().configureInitFrom(mtc::Stage::PARENT, {"eef", "group"});
  ik->properties().configureInitFrom(mtc::Stage::INTERFACE, {"target_pose"});
  return ik;
}

}  // namespace

BambooTaskBuilder::BambooTaskBuilder(rclcpp::Node::SharedPtr node, TaskSettings settings)
    : node_(std::move(node)), s_(std::move(settings)) {
  mtc::Task loader;
  loader.loadRobotModel(node_);
  model_ = loader.getRobotModel();

  sampling_ = std::make_shared<mtc::solvers::PipelinePlanner>(node_);  // OMPL RRTConnect
  interpolation_ = std::make_shared<mtc::solvers::JointInterpolationPlanner>();
  auto cartesian = std::make_shared<mtc::solvers::CartesianPath>();
  cartesian->setMaxVelocityScalingFactor(1.0);
  cartesian->setMaxAccelerationScalingFactor(1.0);
  cartesian->setStepSize(0.005);
  cartesian_ = cartesian;
}

std::unique_ptr<moveit::task_constructor::Task> BambooTaskBuilder::build(double x, double y, double z) const {
  const TaskSettings& s = s_;
  auto task = std::make_unique<mtc::Task>();
  task->stages()->setName("bamboo pick and place");
  task->setRobotModel(model_);

  task->setProperty("group", s.arm_group);
  task->setProperty("eef", s.hand_group);
  task->setProperty("ik_frame", s.hand_frame);

  const auto& sampling = sampling_;
  const auto& interpolation = interpolation_;
  const auto& cartesian = cartesian_;

  // 1. Receive the object pose: a fixed start scene with the bamboo in it.
  auto scene = std::make_shared<planning_scene::PlanningScene>(task->getRobotModel());
  {
    auto& state = scene->getCurrentStateNonConst();
    state.setToDefaultValues();
    state.setToDefaultValues(state.getJointModelGroup(s.arm_group), "home");
    state.setToDefaultValues(state.getJointModelGroup(s.hand_group), "open");
    state.update();
    scene->processCollisionObjectMsg(make_bamboo(s, x, y, z));
  }
  auto start = std::make_unique<mtc::stages::FixedState>("object pose received");
  start->setState(scene);
  mtc::Stage* start_ptr = start.get();
  task->add(std::move(start));

  // 2. Move to the pick: free-space motion to wherever the grasp needs the arm.
  {
    auto connect = std::make_unique<mtc::stages::Connect>(
        "move to pick", mtc::stages::Connect::GroupPlannerVector{{s.arm_group, sampling}});
    connect->setTimeout(s.connect_timeout);
    connect->properties().configureInitFrom(mtc::Stage::PARENT);
    task->add(std::move(connect));
  }

  // 3–5. Approach, grasp, lift.
  mtc::Stage* attach_ptr = nullptr;
  {
    auto pick = std::make_unique<mtc::SerialContainer>("pick bamboo");
    task->properties().exposeTo(pick->properties(), {"eef", "group", "ik_frame"});
    pick->properties().configureInitFrom(mtc::Stage::PARENT, {"eef", "group", "ik_frame"});

    // The gripper and the last arm link touch the bamboo by design. Allow that
    // contact (and only that) before the approach, or MoveIt rejects almost
    // every valid grasp as a collision.
    {
      auto allow = std::make_unique<mtc::stages::ModifyPlanningScene>("allow hand contact");
      allow->allowCollisions(s.object_id, s.contact_links, true);
      pick->insert(std::move(allow));
    }
    {
      auto approach = std::make_unique<mtc::stages::MoveRelative>("approach", cartesian);
      approach->properties().set("marker_ns", "approach");
      approach->properties().set("link", s.hand_frame);
      approach->properties().configureInitFrom(mtc::Stage::PARENT, {"group"});
      approach->setMinMaxDistance(s.approach_min, s.approach_max);
      geometry_msgs::msg::Vector3Stamped dir;
      dir.header.frame_id = s.hand_frame;
      dir.vector.x = 1.0;
      approach->setDirection(dir);
      pick->insert(std::move(approach));
    }
    {
      // Grasp search: 32 angles x up to 32 IK solutions, near-duplicates
      // removed, and a second branch with the palm flipped.
      auto alternatives = std::make_unique<mtc::Alternatives>("grasp candidates");
      pick->properties().exposeTo(alternatives->properties(), {"eef", "group", "ik_frame"});
      alternatives->properties().configureInitFrom(mtc::Stage::PARENT, {"eef", "group", "ik_frame"});
      alternatives->insert(grasp_ik(s, start_ptr, 0.0, "grasp pose IK"));
      if (s.try_flipped_palm) alternatives->insert(grasp_ik(s, start_ptr, M_PI, "grasp pose IK (palm flipped)"));
      pick->insert(std::move(alternatives));
    }
    {
      auto close = std::make_unique<mtc::stages::MoveTo>("close hand", interpolation);
      close->setGroup(s.hand_group);
      close->setGoal("close");
      pick->insert(std::move(close));
    }
    {
      // Attached, the bamboo becomes part of the robot model: its size is
      // accounted for while it is carried.
      auto attach = std::make_unique<mtc::stages::ModifyPlanningScene>("attach bamboo");
      attach->attachObject(s.object_id, s.hand_frame);
      attach_ptr = attach.get();
      pick->insert(std::move(attach));
    }
    {
      auto lift = std::make_unique<mtc::stages::MoveRelative>("lift", cartesian);
      lift->properties().configureInitFrom(mtc::Stage::PARENT, {"group"});
      lift->setMinMaxDistance(s.lift_min, s.lift_max);
      lift->setIKFrame(s.hand_frame);
      lift->properties().set("marker_ns", "lift");
      geometry_msgs::msg::Vector3Stamped dir;
      dir.header.frame_id = s.world_frame;
      dir.vector.z = 1.0;
      lift->setDirection(dir);
      pick->insert(std::move(lift));
    }
    task->add(std::move(pick));
  }

  // 6. Carry: free-space motion with the bamboo attached.
  {
    auto connect = std::make_unique<mtc::stages::Connect>(
        "move to place", mtc::stages::Connect::GroupPlannerVector{{s.arm_group, sampling}});
    connect->setTimeout(s.connect_timeout);
    connect->properties().configureInitFrom(mtc::Stage::PARENT);
    task->add(std::move(connect));
  }

  // 7. Place and release.
  {
    auto place = std::make_unique<mtc::SerialContainer>("place bamboo");
    task->properties().exposeTo(place->properties(), {"eef", "group", "ik_frame"});
    place->properties().configureInitFrom(mtc::Stage::PARENT, {"eef", "group", "ik_frame"});
    {
      auto gen = std::make_unique<mtc::stages::GeneratePlacePose>("generate place pose");
      gen->properties().configureInitFrom(mtc::Stage::PARENT);
      gen->properties().set("marker_ns", "place_pose");
      gen->setObject(s.object_id);
      geometry_msgs::msg::PoseStamped target;
      target.header.frame_id = s.world_frame;
      target.pose.position.x = x + s.place_offset.at(0);
      target.pose.position.y = y + s.place_offset.at(1);
      target.pose.position.z = z + s.place_offset.at(2);
      target.pose.orientation.w = 1.0;
      gen->setPose(target);
      gen->setMonitoredStage(attach_ptr);

      auto ik = std::make_unique<mtc::stages::ComputeIK>("place pose IK", std::move(gen));
      ik->setMaxIKSolutions(static_cast<uint32_t>(s.max_ik_solutions));
      ik->setMinSolutionDistance(s.min_ik_solution_distance);
      ik->setIKFrame(s.object_id);
      ik->properties().configureInitFrom(mtc::Stage::PARENT, {"eef", "group"});
      ik->properties().configureInitFrom(mtc::Stage::INTERFACE, {"target_pose"});
      place->insert(std::move(ik));
    }
    {
      auto open = std::make_unique<mtc::stages::MoveTo>("open hand", interpolation);
      open->setGroup(s.hand_group);
      open->setGoal("open");
      place->insert(std::move(open));
    }
    {
      auto detach = std::make_unique<mtc::stages::ModifyPlanningScene>("release bamboo");
      detach->detachObject(s.object_id, s.hand_frame);
      place->insert(std::move(detach));
    }
    {
      auto retreat = std::make_unique<mtc::stages::MoveRelative>("retreat", cartesian);
      retreat->properties().configureInitFrom(mtc::Stage::PARENT, {"group"});
      retreat->setMinMaxDistance(s.retreat_min, s.retreat_max);
      retreat->setIKFrame(s.hand_frame);
      retreat->properties().set("marker_ns", "retreat");
      geometry_msgs::msg::Vector3Stamped dir;
      dir.header.frame_id = s.hand_frame;
      dir.vector.x = -1.0;
      retreat->setDirection(dir);
      place->insert(std::move(retreat));
    }
    {
      auto forbid = std::make_unique<mtc::stages::ModifyPlanningScene>("forbid hand contact");
      forbid->allowCollisions(s.object_id, s.contact_links, false);
      place->insert(std::move(forbid));
    }
    task->add(std::move(place));
  }

  return task;
}

std::string first_failed_stage(const moveit::task_constructor::Task& task) {
  std::string name;
  task.stages()->traverseRecursively([&](const mtc::Stage& stage, unsigned int /*depth*/) {
    if (!name.empty()) return false;
    const bool is_container = dynamic_cast<const mtc::ContainerBase*>(&stage) != nullptr;
    if (!is_container && stage.solutions().empty() && !stage.failures().empty()) {
      name = stage.name();
      return false;
    }
    return true;
  });
  return name;
}

TaskSettings load_settings(rclcpp::Node& node) {
  TaskSettings s;
  auto get = [&node](const std::string& name, auto& value) {
    using T = std::decay_t<decltype(value)>;
    value = node.declare_parameter<T>(name, value);
  };
  get("arm_group", s.arm_group);
  get("hand_group", s.hand_group);
  get("hand_frame", s.hand_frame);
  get("world_frame", s.world_frame);
  get("contact_links", s.contact_links);
  get("bamboo_radius", s.bamboo_radius);
  get("bamboo_length", s.bamboo_length);
  int64_t angles = s.grasp_angles, ik = s.max_ik_solutions;
  get("grasp_angles", angles);
  get("max_ik_solutions", ik);
  s.grasp_angles = static_cast<int>(angles);
  s.max_ik_solutions = static_cast<int>(ik);
  get("min_ik_solution_distance", s.min_ik_solution_distance);
  get("try_flipped_palm", s.try_flipped_palm);
  get("place_offset", s.place_offset);
  get("connect_timeout", s.connect_timeout);
  return s;
}

}  // namespace bamboo_grasp
