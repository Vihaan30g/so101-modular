// Two one-off checks of the robot model:  ros2 launch so101_sim robot_check.launch.py
//  1. Which link pairs never or always touch, over random poses. Those lines go into so101_moveit_config/srdf/so101.srdf.
//  2. Which MoveIt IK plugin works best for this 5-joint arm, on poses it can certainly reach (made from random joint angles).
#include <chrono>
#include <iostream>
#include <memory>
#include <moveit/kinematics_base/kinematics_base.hpp>
#include <moveit/planning_scene/planning_scene.hpp>
#include <moveit/robot_model/robot_model.hpp>
#include <moveit/robot_state/robot_state.hpp>
#include <pluginlib/class_loader.hpp>
#include <rclcpp/rclcpp.hpp>
#include <srdfdom/model.h>
#include <tf2_eigen/tf2_eigen.hpp>
#include <urdf_parser/urdf_parser.h>

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("robot_check", rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true));
  auto urdf = urdf::parseURDF(node->get_parameter("robot_description").as_string());
  auto srdf = std::make_shared<srdf::Model>();
  srdf->initString(*urdf, node->get_parameter("robot_description_semantic").as_string());
  auto model = std::make_shared<moveit::core::RobotModel>(urdf, srdf);
  const auto * arm = model->getJointModelGroup("arm");
  pluginlib::ClassLoader<kinematics::KinematicsBase> loader("moveit_core", "kinematics::KinematicsBase");

  moveit::core::RobotState state(model);
  random_numbers::RandomNumberGenerator rng(1);

  planning_scene::PlanningScene scene(model);
  auto & acm = scene.getAllowedCollisionMatrixNonConst();
  acm.clear();
  const auto & links = model->getLinkModelNamesWithCollisionGeometry();
  acm.setEntry(links, links, false);
  std::map<std::pair<std::string, std::string>, int> hits;
  constexpr int kPoses = 8000;
  for (int i = 0; i < kPoses; ++i) {
    for (const auto * g : model->getJointModelGroups()) {state.setToRandomPositions(g, rng);}
    state.update();
    collision_detection::CollisionRequest request;
    collision_detection::CollisionResult result;
    request.contacts = true; request.max_contacts = 500; request.max_contacts_per_pair = 1;
    scene.checkSelfCollision(request, result, state, acm);
    for (const auto & c : result.contacts) {++hits[c.first];}
  }
  for (size_t a = 0; a < links.size(); ++a) {
    for (size_t b = a + 1; b < links.size(); ++b) {
      const auto key = std::minmax(links[a], links[b]);
      const auto it = hits.find({key.first, key.second});
      const double share = it == hits.end() ? 0.0 : 1.0 * it->second / kPoses;
      printf("%5.1f%%  %s  %s\n", share * 100, links[a].c_str(), links[b].c_str());
    }
  }
  constexpr int kN = 1000;
  std::vector<Eigen::Isometry3d> targets;
  std::vector<std::vector<double>> seeds;
  while (targets.size() < kN) {
    state.setToRandomPositions(arm, rng);
    state.update();
    const auto T = state.getGlobalLinkTransform("gripper_link");
    if (T.translation().x() < 0.12 || T.translation().z() < 0.0) {continue;}     // in front of the robot, above the table
    targets.push_back(T);
    std::vector<double> q;
    state.setToRandomPositions(arm, rng);
    state.copyJointGroupPositions(arm, q);
    seeds.push_back(q);
  }
  for (const std::string name : {"kdl_kinematics_plugin/KDLKinematicsPlugin", "trac_ik_kinematics_plugin/TRAC_IKKinematicsPlugin",
      "pick_ik/PickIkPlugin"})
  {
    try {
      auto solver = loader.createUniqueInstance(name);
      if (!solver->initialize(node, *model, "arm", "base_link", {"gripper_link"}, 0.005)) {std::cout << name << ": init failed\n"; continue;}
      std::vector<double> ms;
      int ok = 0;
      double worst_mm = 0, worst_deg = 0;
      for (int i = 0; i < kN; ++i) {
        std::vector<double> q;
        moveit_msgs::msg::MoveItErrorCodes code;
        const auto t = std::chrono::steady_clock::now();
        const bool found = solver->searchPositionIK(tf2::toMsg(targets[i]), seeds[i], 0.02, q, code);
        ms.push_back(std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t).count());
        if (!found) {continue;}
        state.setJointGroupPositions(arm, q);
        state.update();
        const Eigen::Isometry3d d = targets[i].inverse() * state.getGlobalLinkTransform("gripper_link");
        const double mm = d.translation().norm() * 1e3, deg = Eigen::AngleAxisd(d.linear()).angle() * 57.2958;
        if (mm < 1 && deg < 1 && state.satisfiesBounds(arm)) {++ok; worst_mm = std::max(worst_mm, mm); worst_deg = std::max(worst_deg, deg);}
      }
      std::sort(ms.begin(), ms.end());
      printf("%-50s solved %5.1f%%  median %.2f ms  p95 %.2f ms  worst error %.3f mm %.3f deg\n", name.c_str(), 100.0 * ok / kN,
        ms[kN / 2], ms[kN * 95 / 100], worst_mm, worst_deg);
    } catch (const std::exception & e) {std::cout << name << ": " << e.what() << "\n";}
  }
  rclcpp::shutdown();
}
