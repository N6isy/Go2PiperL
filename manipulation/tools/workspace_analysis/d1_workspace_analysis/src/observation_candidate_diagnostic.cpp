#include <filesystem>
#include <fstream>
#include <iomanip>
#include <limits>
#include <map>
#include <memory>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <Eigen/Geometry>
#include <geometry_msgs/msg/pose.hpp>
#include <moveit/collision_detection/collision_common.h>
#include <moveit/kinematic_constraints/utils.h>
#include <moveit/planning_pipeline/planning_pipeline.h>
#include <moveit/planning_scene/planning_scene.h>
#include <moveit/robot_model_loader/robot_model_loader.h>
#include <moveit/robot_state/conversions.h>
#include <moveit_msgs/msg/attached_collision_object.hpp>
#include <moveit_msgs/msg/collision_object.hpp>
#include <moveit_msgs/msg/move_it_error_codes.hpp>
#include <rclcpp/rclcpp.hpp>
#include <shape_msgs/msg/solid_primitive.hpp>

#include "d1_manipulation/observation_geometry.hpp"

namespace d1_workspace_analysis
{
namespace
{
template<typename T>
T parameterOrDeclare(
  const rclcpp::Node::SharedPtr& node, const std::string& name, const T& fallback)
{
  if (node->has_parameter(name)) {
    T value;
    if (node->get_parameter(name, value)) return value;
  }
  return node->declare_parameter<T>(name, fallback);
}

moveit_msgs::msg::CollisionObject boxObject(
  const std::string& id, const Eigen::Vector3d& centre,
  const Eigen::Vector3d& dimensions)
{
  moveit_msgs::msg::CollisionObject object;
  object.header.frame_id = "base_link";
  object.id = id;
  shape_msgs::msg::SolidPrimitive box;
  box.type = shape_msgs::msg::SolidPrimitive::BOX;
  box.dimensions = {dimensions.x(), dimensions.y(), dimensions.z()};
  object.primitives.push_back(box);
  geometry_msgs::msg::Pose pose;
  pose.position.x = centre.x();
  pose.position.y = centre.y();
  pose.position.z = centre.z();
  pose.orientation.w = 1.0;
  object.primitive_poses.push_back(pose);
  object.operation = moveit_msgs::msg::CollisionObject::ADD;
  return object;
}

std::string csvEscape(const std::string& value)
{
  std::string escaped{"\""};
  for (const char character : value) {
    if (character == '\"') escaped += '\"';
    escaped += character;
  }
  escaped += '\"';
  return escaped;
}

std::string jointValues(
  const moveit::core::RobotState& state,
  const moveit::core::JointModelGroup* group)
{
  std::vector<double> values;
  state.copyJointGroupPositions(group, values);
  std::ostringstream stream;
  stream << std::fixed << std::setprecision(7);
  for (std::size_t index = 0; index < values.size(); ++index) {
    if (index != 0) stream << ';';
    stream << values[index];
  }
  return stream.str();
}

struct CollisionReport
{
  bool collision{false};
  double distance{std::numeric_limits<double>::infinity()};
  std::string pairs{"NONE"};
};
}  // namespace

class ObservationCandidateDiagnostic
{
public:
  explicit ObservationCandidateDiagnostic(const rclcpp::Node::SharedPtr& node)
  : node_(node)
  {
    output_csv_ = parameterOrDeclare(
      node_, "output_csv", std::string("/tmp/d1_observation_candidates.csv"));
    target_ = Eigen::Vector3d(
      parameterOrDeclare(node_, "target_x_m", 0.0),
      parameterOrDeclare(node_, "target_y_m", -0.26),
      parameterOrDeclare(node_, "target_z_m", -0.20));
    start_positions_ = parameterOrDeclare<std::vector<double>>(
      node_, "start_joint_positions", {0.0, -1.5516, 1.5638, 0.0, 0.0244, -0.0052});
    stowed_positions_ = parameterOrDeclare<std::vector<double>>(
      node_, "stowed_joint_positions", {0.0, -1.54, 1.55, 0.0, 0.0, 0.0});
    beta_degrees_ = parameterOrDeclare<std::vector<double>>(
      node_, "beta_degrees", {0.0, -5.0, 5.0, -10.0, 10.0, -15.0, 15.0});
    alpha_degrees_ = parameterOrDeclare<std::vector<double>>(
      node_, "alpha_degrees", {65.0, 70.0, 60.0, 55.0, 50.0, 45.0, 40.0, 35.0, 30.0});
    distances_m_ = parameterOrDeclare<std::vector<double>>(
      node_, "distances_m", {0.60, 0.55, 0.50, 0.45, 0.40, 0.35, 0.30});
    ik_timeout_s_ = parameterOrDeclare(node_, "ik_timeout_s", 0.05);
    planning_time_s_ = parameterOrDeclare(node_, "planning_time_s", 0.50);
    gripper_position_ = parameterOrDeclare(node_, "gripper_position_m", 0.03);
    const auto transform_values = parameterOrDeclare<std::vector<double>>(
      node_, "T_link6_color_optical", {
        0.007802511223, 0.969491460227, 0.245000876253, -0.113433495391,
        -0.999491412298, -0.000014772168, 0.031889128609, 0.033016808957,
        0.030919857055, -0.245125087105, 0.968998273534, -0.051772117970,
        0.0, 0.0, 0.0, 1.0});
    if (start_positions_.size() != 6 || stowed_positions_.size() != 6 ||
      transform_values.size() != 16 || !target_.allFinite())
    {
      throw std::invalid_argument("invalid diagnostic start, STOWED, target, or camera transform");
    }
    Eigen::Matrix4d transform_matrix;
    for (std::size_t row = 0; row < 4; ++row) {
      for (std::size_t column = 0; column < 4; ++column) {
        transform_matrix(row, column) = transform_values[4 * row + column];
      }
    }
    link6_from_camera_.matrix() = transform_matrix;

    model_loader_ = std::make_shared<robot_model_loader::RobotModelLoader>(
      node_, "robot_description");
    model_ = model_loader_->getModel();
    if (!model_) throw std::runtime_error("failed to load robot model");
    arm_ = model_->getJointModelGroup("arm");
    if (!arm_) throw std::runtime_error("MoveIt group 'arm' is unavailable");
    scene_ = std::make_shared<planning_scene::PlanningScene>(model_);
    applyStaticScene();
    pipeline_ = std::make_shared<planning_pipeline::PlanningPipeline>(
      model_, node_, "ompl", "ompl_interface/OMPLPlanner", std::vector<std::string>{});
    pipeline_->displayComputedMotionPlans(false);
    pipeline_->publishReceivedRequests(false);
  }

  void run()
  {
    moveit::core::RobotState start(model_);
    start.setToDefaultValues();
    start.setJointGroupPositions(arm_, start_positions_);
    start.setVariablePosition("Joint6", gripper_position_);
    start.update();

    moveit::core::RobotState canonical(model_);
    canonical.setToDefaultValues();
    canonical.setJointGroupPositions(arm_, stowed_positions_);
    canonical.setVariablePosition("Joint6", gripper_position_);
    canonical.update();

    const auto start_collision = collisionReport(start);
    const auto canonical_collision = collisionReport(canonical);
    RCLCPP_INFO(
      node_->get_logger(),
      "PLAN-ONLY start audit: measured_bounds=%s measured_collision=%s pairs=%s; "
      "canonical_bounds=%s canonical_collision=%s pairs=%s",
      start.satisfiesBounds(arm_) ? "valid" : "invalid",
      start_collision.collision ? "true" : "false", start_collision.pairs.c_str(),
      canonical.satisfiesBounds(arm_) ? "valid" : "invalid",
      canonical_collision.collision ? "true" : "false", canonical_collision.pairs.c_str());

    std::filesystem::create_directories(std::filesystem::path(output_csv_).parent_path());
    std::ofstream output(output_csv_);
    if (!output) throw std::runtime_error("cannot open diagnostic CSV: " + output_csv_);
    output << "index,beta_deg,alpha_deg,distance_m,camera_x,camera_y,camera_z,"
              "link6_x,link6_y,link6_z,start_valid,ik_raw,goal_valid,collision_pairs,"
              "ik_collision_free,plan_result,goal_joints\n";
    output << std::fixed << std::setprecision(7);

    const auto candidates = d1_manipulation::generateObservationCandidates(
      target_, Eigen::Vector3d::UnitZ(), beta_degrees_, alpha_degrees_, distances_m_);
    std::map<std::string, std::size_t> counts;
    std::size_t first_plan_ok = 0;
    for (std::size_t index = 0; index < candidates.size(); ++index) {
      const auto& candidate = candidates[index];
      Eigen::Isometry3d base_from_camera = Eigen::Isometry3d::Identity();
      base_from_camera.linear() = candidate.planning_from_camera;
      base_from_camera.translation() = candidate.camera_position;
      const Eigen::Isometry3d base_from_link6 = base_from_camera * link6_from_camera_.inverse();

      moveit::core::RobotState raw_goal(start);
      const bool raw_ik = raw_goal.setFromIK(
        arm_, base_from_link6, "Link6", ik_timeout_s_);
      raw_goal.update();
      const auto goal_collision = raw_ik ? collisionReport(raw_goal) : CollisionReport{};

      moveit::core::RobotState valid_goal(start);
      const bool collision_free_ik = solveCollisionFreeIk(valid_goal, base_from_link6);
      std::string plan_result;
      if (start_collision.collision || !start.satisfiesBounds(arm_)) {
        plan_result = "START_INVALID";
      } else if (!raw_ik) {
        plan_result = "IK_NONE";
      } else if (!collision_free_ik) {
        plan_result = goal_collision.collision ? "IK_COLLISION" : "IK_NO_VALID_SOLUTION";
      } else {
        plan_result = planBetween(start, valid_goal) ? "PLAN_OK" : "PLAN_FAILED";
      }
      ++counts[plan_result];
      if (plan_result == "PLAN_OK" && first_plan_ok == 0) first_plan_ok = index + 1;

      output << index + 1 << ',' << candidate.beta_deg << ',' << candidate.alpha_deg << ','
             << candidate.distance_m << ',' << candidate.camera_position.x() << ','
             << candidate.camera_position.y() << ',' << candidate.camera_position.z() << ','
             << base_from_link6.translation().x() << ',' << base_from_link6.translation().y() << ','
             << base_from_link6.translation().z() << ','
             << ((!start_collision.collision && start.satisfiesBounds(arm_)) ? 1 : 0) << ','
             << (raw_ik ? 1 : 0) << ','
             << ((raw_ik && !goal_collision.collision && raw_goal.satisfiesBounds(arm_)) ? 1 : 0)
             << ',' << csvEscape(raw_ik ? goal_collision.pairs : "IK_NONE") << ','
             << (collision_free_ik ? 1 : 0) << ',' << plan_result << ','
             << csvEscape(collision_free_ik ? jointValues(valid_goal, arm_) :
                (raw_ik ? jointValues(raw_goal, arm_) : "")) << '\n';
    }
    output.close();

    std::ostringstream summary;
    for (const auto& [name, count] : counts) summary << ' ' << name << '=' << count;
    RCLCPP_INFO(
      node_->get_logger(), "PLAN-ONLY candidate matrix:%s first_plan_ok=%zu output=%s",
      summary.str().c_str(), first_plan_ok, output_csv_.c_str());
  }

private:
  void applyStaticScene()
  {
    const auto ground = boxObject(
      "ground", Eigen::Vector3d(0.3, 0.0, -0.235248769402),
      Eigen::Vector3d(2.0, 2.0, 0.02));
    if (!scene_->processCollisionObjectMsg(ground)) {
      throw std::runtime_error("failed to add ground collision");
    }
    moveit_msgs::msg::AttachedCollisionObject go2;
    go2.link_name = "base_link";
    go2.touch_links = {"base_link"};
    go2.object = boxObject(
      "go2_platform", Eigen::Vector3d(-0.044763, 0.0, -0.096688269402),
      Eigen::Vector3d(0.753442, 0.338254, 0.255121));
    if (!scene_->processAttachedCollisionObjectMsg(go2)) {
      throw std::runtime_error("failed to attach Go2 collision box");
    }
  }

  CollisionReport collisionReport(moveit::core::RobotState& state) const
  {
    state.update();
    collision_detection::CollisionRequest request;
    request.group_name = "arm";
    request.contacts = true;
    request.max_contacts = 100;
    request.max_contacts_per_pair = 5;
    request.distance = true;
    collision_detection::CollisionResult result;
    scene_->checkCollision(request, result, state);
    std::set<std::string> unique_pairs;
    for (const auto& entry : result.contacts) {
      unique_pairs.insert(entry.first.first + "<->" + entry.first.second);
    }
    std::ostringstream pairs;
    if (unique_pairs.empty()) {
      pairs << "NONE";
    } else {
      bool first = true;
      for (const auto& pair : unique_pairs) {
        if (!first) pairs << ';';
        pairs << pair;
        first = false;
      }
    }
    return {result.collision, result.distance, pairs.str()};
  }

  bool solveCollisionFreeIk(
    moveit::core::RobotState& solution, const Eigen::Isometry3d& target) const
  {
    solution.setToDefaultValues();
    solution.setJointGroupPositions(arm_, start_positions_);
    solution.setVariablePosition("Joint6", gripper_position_);
    solution.update();
    const moveit::core::GroupStateValidityCallbackFn callback =
      [this](moveit::core::RobotState* state, const moveit::core::JointModelGroup* group,
      const double* values)
      {
        state->setJointGroupPositions(group, values);
        state->update();
        return state->satisfiesBounds(arm_) && !scene_->isStateColliding(*state, "arm", false);
      };
    return solution.setFromIK(arm_, target, "Link6", ik_timeout_s_, callback);
  }

  bool planBetween(
    const moveit::core::RobotState& start,
    const moveit::core::RobotState& goal) const
  {
    planning_interface::MotionPlanRequest request;
    request.group_name = "arm";
    request.planner_id = "RRTConnectkConfigDefault";
    request.allowed_planning_time = planning_time_s_;
    request.num_planning_attempts = 1;
    request.workspace_parameters.header.frame_id = "base_link";
    request.workspace_parameters.min_corner.x = -1.0;
    request.workspace_parameters.min_corner.y = -1.0;
    request.workspace_parameters.min_corner.z = -1.0;
    request.workspace_parameters.max_corner.x = 1.0;
    request.workspace_parameters.max_corner.y = 1.0;
    request.workspace_parameters.max_corner.z = 1.0;
    moveit::core::robotStateToRobotStateMsg(start, request.start_state);
    request.start_state.is_diff = false;
    request.goal_constraints.push_back(
      kinematic_constraints::constructGoalConstraints(goal, arm_, 1e-3));
    planning_interface::MotionPlanResponse response;
    const bool generated = pipeline_->generatePlan(scene_, request, response);
    if (!generated || response.error_code_.val != moveit_msgs::msg::MoveItErrorCodes::SUCCESS ||
      !response.trajectory_ || response.trajectory_->empty())
    {
      return false;
    }
    for (std::size_t index = 0; index < response.trajectory_->getWayPointCount(); ++index) {
      moveit::core::RobotState waypoint(response.trajectory_->getWayPoint(index));
      if (!waypoint.satisfiesBounds(arm_) || scene_->isStateColliding(waypoint, "arm", false)) {
        return false;
      }
    }
    return true;
  }

  rclcpp::Node::SharedPtr node_;
  std::shared_ptr<robot_model_loader::RobotModelLoader> model_loader_;
  moveit::core::RobotModelPtr model_;
  const moveit::core::JointModelGroup* arm_{nullptr};
  planning_scene::PlanningScenePtr scene_;
  planning_pipeline::PlanningPipelinePtr pipeline_;
  Eigen::Vector3d target_{Eigen::Vector3d::Zero()};
  Eigen::Isometry3d link6_from_camera_{Eigen::Isometry3d::Identity()};
  std::string output_csv_;
  std::vector<double> start_positions_, stowed_positions_;
  std::vector<double> beta_degrees_, alpha_degrees_, distances_m_;
  double ik_timeout_s_{0.05};
  double planning_time_s_{0.50};
  double gripper_position_{0.03};
};
}  // namespace d1_workspace_analysis

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  try {
    auto node = std::make_shared<rclcpp::Node>(
      "d1_observation_candidate_diagnostic",
      rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true));
    d1_workspace_analysis::ObservationCandidateDiagnostic diagnostic(node);
    diagnostic.run();
    rclcpp::shutdown();
    return 0;
  } catch (const std::exception& error) {
    RCLCPP_FATAL(rclcpp::get_logger("d1_observation_candidate_diagnostic"), "%s", error.what());
    rclcpp::shutdown();
    return 1;
  }
}
