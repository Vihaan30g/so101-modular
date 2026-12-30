// Action server `pick_place`: builds one MoveIt Task Constructor (MTC) task per request, plans it and can execute it.
//
//   current state -> open gripper -> move to pick -> [approach, grasp, close, attach, lift]
//                 -> move to place -> [lower, place pose, open, detach, retreat] -> go home
//
// All grasps are offered at once. MTC tries the cheapest first and falls back to the next one when any later stage fails.
#include <cmath>
#include <map>
#include <memory>
#include <mutex>
#include <queue>
#include <string>
#include <thread>
#include <vector>

#include <Eigen/Geometry>
#include <moveit/planning_scene/planning_scene.hpp>
#include <moveit/move_group_interface/move_group_interface.hpp>
#include <moveit/planning_scene_interface/planning_scene_interface.hpp>
#include <moveit/robot_trajectory/robot_trajectory.hpp>
#include <moveit/task_constructor/container.h>
#include <moveit/task_constructor/solvers/cartesian_path.h>
#include <moveit/task_constructor/solvers/joint_interpolation.h>
#include <moveit/task_constructor/solvers/pipeline_planner.h>
#include <moveit/task_constructor/stages.h>
#include <moveit/task_constructor/storage.h>
#include <moveit/task_constructor/task.h>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <so101_interfaces/action/pick_place.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <tf2_eigen/tf2_eigen.hpp>

namespace mtc = moveit::task_constructor;
using PickPlace = so101_interfaces::action::PickPlace;
using GoalHandle = rclcpp_action::ServerGoalHandle<PickPlace>;

namespace
{
constexpr char kArm[] = "arm";
constexpr char kGripper[] = "gripper";
constexpr char kHandLink[] = "gripper_link";
constexpr char kTable[] = "table";
constexpr double kPi = 3.14159265358979;

/// Hands a list of ready-made gripper poses to MTC: the grasps that came out of the perception side.
class GraspCandidates : public mtc::MonitoringGenerator
{
public:
  GraspCandidates(const std::string & name, const geometry_msgs::msg::PoseArray & grasps, const std::vector<double> & costs)
  : MonitoringGenerator(name), grasps_(grasps), costs_(costs) {}

  bool canCompute() const override {return !waiting_.empty();}
  void compute() override
  {
    const auto scene = waiting_.front()->end()->scene();
    waiting_.pop();
    for (size_t i = 0; i < grasps_.poses.size(); ++i) {
      geometry_msgs::msg::PoseStamped target;
      target.header.frame_id = grasps_.header.frame_id;
      target.pose = grasps_.poses[i];
      mtc::InterfaceState state(scene->diff());
      state.properties().set("target_pose", target);
      mtc::SubTrajectory t;
      t.setCost(costs_[i]);
      t.setComment("grasp " + std::to_string(i));
      spawn(std::move(state), std::move(t));
    }
  }

protected:
  void onNewSolution(const mtc::SolutionBase & s) override {waiting_.push(&s);}

private:
  geometry_msgs::msg::PoseArray grasps_;
  std::vector<double> costs_;
  std::queue<const mtc::SolutionBase *> waiting_;
};

/// Closes the jaws until they touch the object, and then a bit further to press on it.
///
/// Closing "fully" would be simpler, but then the plan believes the moving jaw is further in than it really is, and the arm
/// can knock over a neighbour with it.
class CloseOnObject : public mtc::PropagatingForward
{
public:
  CloseOnObject(const std::string & name, const std::string & object, mtc::solvers::PlannerInterfacePtr planner)
  : PropagatingForward(name), object_(object), planner_(std::move(planner)) {}

  void init(const moveit::core::RobotModelConstPtr & model) override
  {
    PropagatingForward::init(model);
    planner_->init(model);
  }
  void computeForward(const mtc::InterfaceState & from) override
  {
    const auto start = from.scene();
    auto end = start->diff();
    auto & robot = end->getCurrentStateNonConst();
    const auto * group = robot.getJointModelGroup(kGripper);
    // look only at contact between the hand and this object
    collision_detection::AllowedCollisionMatrix acm(start->getRobotModel()->getLinkModelNames(), true);
    acm.setEntry(object_, true);
    for (const auto & l : group->getLinkModelNamesWithCollisionGeometry()) {acm.setEntry(object_, l, false);}
    const double open = robot.getVariablePosition(kGripper);
    double contact = kClosed;
    for (double q = open; q > kClosed; q -= 0.01) {
      robot.setVariablePosition(kGripper, q);
      robot.update();
      collision_detection::CollisionRequest request;
      collision_detection::CollisionResult result;
      end->checkCollision(request, result, robot, acm);
      if (result.collision) {contact = q; break;}
    }
    mtc::SubTrajectory solution;
    if (contact == kClosed) {
      solution.markAsFailure("the jaws close without touching the object");
    } else {
      robot.setVariablePosition(kGripper, std::max(contact - kSqueeze, kClosed));
      robot.update();
      robot_trajectory::RobotTrajectoryPtr trajectory;
      const auto result = planner_->plan(start, end, group, 5.0, trajectory);
      if (!result) {solution.markAsFailure(result.message);}
      solution.setTrajectory(trajectory);
    }
    sendForward(from, mtc::InterfaceState(end), std::move(solution));
  }

private:
  // The fixed jaw starts 7 mm beside the object, so after first contact the moving jaw pushes the object across that gap
  // (about 0.10 rad) before both jaws press on it. The rest is the actual squeeze. 0.1 rad is about 7 mm at the fingertips.
  static constexpr double kClosed = -0.17, kSqueeze = 0.10 + 0.12;
  std::string object_;
  mtc::solvers::PlannerInterfacePtr planner_;
};

/// Proposes where the hand must be to put the held object down.
///
/// The object stays upright and may turn about the vertical. With 5 joints the hand must point along the arm's own vertical
/// plane, so for a given place only certain turns are possible. They are found by solving for the turn at which the hand's
/// roll axis meets the shoulder_pan axis; free turning is added when the hand points almost straight down.
class PlaceCandidates : public mtc::MonitoringGenerator
{
public:
  PlaceCandidates(const std::string & name, const std::string & object, const std::vector<geometry_msgs::msg::Point> & places)
  : MonitoringGenerator(name), object_(object), places_(places) {}

  bool canCompute() const override {return !waiting_.empty();}
  void compute() override
  {
    const auto scene = waiting_.front()->end()->scene();
    waiting_.pop();
    const auto & robot = scene->getCurrentState();
    const Eigen::Isometry3d hand = robot.getGlobalLinkTransform(kHandLink);
    const Eigen::Isometry3d object = robot.getAttachedBody(object_)->getGlobalPose();
    const Eigen::Isometry3d object_hand = object.inverse() * hand;
    const Eigen::Isometry3d pan = robot.getGlobalLinkTransform("shoulder_link");
    // sideways distance between the roll axis and the pan axis in the current, reachable pose: a constant of the arm
    const double side = miss(hand, pan);

    for (size_t k = 0; k < places_.size(); ++k) {
      Eigen::Isometry3d base = object;
      base.translation().head<2>() << places_[k].x, places_[k].y;
      auto pose = [&](double turn) {
          Eigen::Isometry3d t = base;
          t.linear() = Eigen::AngleAxisd(turn, Eigen::Vector3d::UnitZ()).toRotationMatrix() * object.linear();
          return t * object_hand;
        };
      auto f = [&](double turn) {return miss(pose(turn), pan) - side;};
      constexpr int kSteps = 72;
      double previous = f(-kPi);
      for (int i = 1; i <= kSteps; ++i) {
        double a = -kPi + 2 * kPi * (i - 1) / kSteps, b = -kPi + 2 * kPi * i / kSteps;
        const double now = f(b);
        if (previous * now <= 0) {
          double fa = previous;
          for (int n = 0; n < 40; ++n) {
            const double m = (a + b) / 2, fm = f(m);
            if (fa * fm <= 0) {b = m;} else {a = m; fa = fm;}
          }
          const double turn = (a + b) / 2;
          offer(*scene, pose(turn), k + 0.05 * std::abs(turn));
        }
        previous = now;
      }
    }
  }

protected:
  void onNewSolution(const mtc::SolutionBase & s) override {waiting_.push(&s);}

private:
  /// Horizontal distance (signed) from the pan axis to the line through the hand's roll axis.
  static double miss(const Eigen::Isometry3d & hand, const Eigen::Isometry3d & pan)
  {
    const Eigen::Vector2d a = hand.linear().col(2).head<2>();
    const Eigen::Vector2d d = (hand.translation() - pan.translation()).head<2>();
    const double n = std::max(a.norm(), 1e-6);
    return (d.x() * a.y() - d.y() * a.x()) / n;
  }
  void offer(const planning_scene::PlanningScene & scene, const Eigen::Isometry3d & hand, double cost)
  {
    geometry_msgs::msg::PoseStamped target;
    target.header.frame_id = scene.getPlanningFrame();
    target.pose = tf2::toMsg(hand);
    target.pose.position.z += 0.002;       // release just above the table instead of pressing into it
    mtc::InterfaceState state(scene.diff());
    state.properties().set("target_pose", target);
    mtc::SubTrajectory t;
    t.setCost(cost);
    spawn(std::move(state), std::move(t));
  }

  std::string object_;
  std::vector<geometry_msgs::msg::Point> places_;
  std::queue<const mtc::SolutionBase *> waiting_;
};
}  // namespace

class PickPlaceServer : public rclcpp::Node
{
public:
  PickPlaceServer()
  : Node("pick_place_server", rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true))
  {
    server_ = rclcpp_action::create_server<PickPlace>(
      this, "pick_place",
      [this](const auto &, std::shared_ptr<const PickPlace::Goal> goal) {
        const bool bad = goal->grasps.poses.empty() || goal->grasps.poses.size() != goal->costs.size() || goal->places.empty();
        if (bad) {RCLCPP_ERROR(get_logger(), "Rejected: needs grasps, one cost per grasp, and a place");}
        return bad || busy_ ? rclcpp_action::GoalResponse::REJECT : rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
      },
      [this](const auto &) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (task_) {task_->preempt();}
        return rclcpp_action::CancelResponse::ACCEPT;
      },
      [this](std::shared_ptr<GoalHandle> handle) {
        busy_ = true;
        if (worker_.joinable()) {worker_.join();}
        worker_ = std::thread([this, handle] {run(handle); busy_ = false;});
      });
    callbacks_ = create_callback_group(rclcpp::CallbackGroupType::Reentrant);
    recover_ = create_service<std_srvs::srv::Trigger>(
      "recover",
      [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>, std::shared_ptr<std_srvs::srv::Trigger::Response> r) {
        r->success = !busy_ && recover();
        r->message = r->success ? "arm is home" : busy_ ? "busy" : "could not reach home";
      }, rclcpp::ServicesQoS(), callbacks_);
  }
  ~PickPlaceServer() override {if (worker_.joinable()) {worker_.join();}}

private:
  /// After a failed run: open the hand (whatever it holds is let go) and drive home around the known obstacles.
  bool recover()
  {
    using Move = moveit::planning_interface::MoveGroupInterface;
    clearScene(true);
    Move hand(shared_from_this(), kGripper), arm(shared_from_this(), kArm);
    hand.setNamedTarget("open");
    hand.move();
    arm.setPlanningTime(3.0);
    arm.setNamedTarget("home");
    if (arm.move() == moveit::core::MoveItErrorCode::SUCCESS) {return true;}
    // Probably touching something, and MoveIt refuses to start from a contact. Lean the upper arm back a little, which raises the
    // hand, then plan again. Known objects are ignored now; the table and the arm itself are still avoided.
    clearScene(false);
    const auto now = arm.getCurrentState(2.0);
    if (!now) {return false;}
    robot_trajectory::RobotTrajectory back(now->getRobotModel(), kArm);
    auto raised = *now;
    raised.setVariablePosition("shoulder_lift", std::max(now->getVariablePosition("shoulder_lift") - 0.35, -1.7));
    back.addSuffixWayPoint(*now, 0.0);
    back.addSuffixWayPoint(raised, 2.0);
    moveit_msgs::msg::RobotTrajectory message;
    back.getRobotTrajectoryMsg(message);
    arm.execute(message);
    return arm.move() == moveit::core::MoveItErrorCode::SUCCESS;
  }

  void clearScene(bool only_target)
  {
    moveit::planning_interface::PlanningSceneInterface psi;
    for (const auto & a : psi.getAttachedObjects()) {
      auto o = a.second;
      o.object.operation = moveit_msgs::msg::CollisionObject::REMOVE;
      psi.applyAttachedCollisionObject(o);
    }
    std::vector<std::string> names;
    for (const auto & n : psi.getKnownObjectNames()) {if (!only_target || n == "target") {names.push_back(n);}}
    psi.removeCollisionObjects(names);
    rclcpp::sleep_for(std::chrono::milliseconds(200));
  }

  void build(mtc::Task & t, const PickPlace::Goal & goal)
  {
    const std::string object = goal.target.id;
    t.stages()->setName("SO101 pick and place");
    t.loadRobotModel(shared_from_this());
    t.setProperty("group", std::string(kArm));
    t.setProperty("eef", std::string("hand"));
    t.setProperty("ik_frame", std::string(kHandLink));
    auto links = t.getRobotModel()->getJointModelGroup(kGripper)->getLinkModelNamesWithCollisionGeometry();
    links.emplace_back(kHandLink);

    auto sampling = std::make_shared<mtc::solvers::PipelinePlanner>(shared_from_this());
    auto carrying = std::make_shared<mtc::solvers::PipelinePlanner>(shared_from_this());
    carrying->setMaxVelocityScalingFactor(0.4);       // gently: a fast swing makes the object slip out of the jaws
    carrying->setMaxAccelerationScalingFactor(0.25);
    auto joints = std::make_shared<mtc::solvers::JointInterpolationPlanner>();
    auto straight = std::make_shared<mtc::solvers::CartesianPath>();
    straight->setMaxVelocityScalingFactor(0.3);
    straight->setMaxAccelerationScalingFactor(0.3);
    straight->setStepSize(0.004);

    auto gripper = [&](const std::string & name, const std::string & pose) {
        auto s = std::make_unique<mtc::stages::MoveTo>(name, joints);
        s->setGroup(kGripper);
        s->setGoal(pose);
        return s;
      };
    auto line = [&](const std::string & name, const std::string & frame, double z, double min, double max) {
        auto s = std::make_unique<mtc::stages::MoveRelative>(name, straight);
        s->properties().configureInitFrom(mtc::Stage::PARENT, {"group"});
        s->setIKFrame(kHandLink);
        s->setMinMaxDistance(min, max);
        geometry_msgs::msg::Vector3Stamped d;
        d.header.frame_id = frame;
        d.vector.z = z;
        s->setDirection(d);
        return s;
      };
    auto connect = [&](const std::string & name, const mtc::solvers::PlannerInterfacePtr & planner) {
        auto s = std::make_unique<mtc::stages::Connect>(name, mtc::stages::Connect::GroupPlannerVector{{kArm, planner}});
        s->setTimeout(2.0);
        s->properties().configureInitFrom(mtc::Stage::PARENT);
        return s;
      };
    auto ik = [&](const std::string & name, std::unique_ptr<mtc::Stage> poses) {
        auto s = std::make_unique<mtc::stages::ComputeIK>(name, std::move(poses));
        s->setMaxIKSolutions(2);                      // elbow up and elbow down
        s->setMinSolutionDistance(0.5);
        s->setIKFrame(kHandLink);
        s->properties().configureInitFrom(mtc::Stage::PARENT, {"eef", "group"});
        s->properties().configureInitFrom(mtc::Stage::INTERFACE, {"target_pose"});
        return s;
      };
    auto container = [&](const std::string & name) {
        auto c = std::make_unique<mtc::SerialContainer>(name);
        t.properties().exposeTo(c->properties(), {"eef", "group", "ik_frame"});
        c->properties().configureInitFrom(mtc::Stage::PARENT, {"eef", "group", "ik_frame"});
        return c;
      };
    auto allow = [&](const std::string & name, const std::string & a, const std::vector<std::string> & b, bool yes) {
        auto s = std::make_unique<mtc::stages::ModifyPlanningScene>(name);
        s->allowCollisions(a, b, yes);
        return s;
      };

    t.add(std::make_unique<mtc::stages::CurrentState>("current state"));
    auto open = gripper("open gripper", "open");
    mtc::Stage * opened = open.get();
    t.add(std::move(open));
    t.add(connect("move to pick", sampling));

    mtc::Stage * holding = nullptr;
    {
      auto pick = container("pick");
      // The hand points along gripper_link -Z. That axis lies in the arm's plane, so a straight approach is always possible.
      pick->insert(line("approach", kHandLink, -1.0, 0.03, 0.07));
      auto grasps = std::make_unique<GraspCandidates>("grasps", goal.grasps, goal.costs);
      grasps->setMonitoredStage(opened);
      pick->insert(ik("grasp pose", std::move(grasps)));
      pick->insert(allow("allow hand to touch object", object, links, true));
      pick->insert(std::make_unique<CloseOnObject>("close gripper", object, joints));
      auto attach = std::make_unique<mtc::stages::ModifyPlanningScene>("attach object");
      attach->attachObject(object, kHandLink);
      holding = attach.get();
      pick->insert(std::move(attach));
      pick->insert(allow("allow object to touch table", object, {kTable}, true));
      pick->insert(line("lift", "world", 1.0, 0.03, 0.07));
      pick->insert(allow("forbid object to touch table", object, {kTable}, false));
      t.add(std::move(pick));
    }
    t.add(connect("move to place", carrying));
    {
      auto place = container("place");
      place->insert(allow("allow object to touch table again", object, {kTable}, true));
      place->insert(line("lower", "world", -1.0, 0.02, 0.06));
      auto poses = std::make_unique<PlaceCandidates>("place poses", object, goal.places);
      poses->setMonitoredStage(holding);
      place->insert(ik("place pose", std::move(poses)));
      place->insert(gripper("release", "open"));
      auto detach = std::make_unique<mtc::stages::ModifyPlanningScene>("detach object");
      detach->detachObject(object, kHandLink);
      place->insert(std::move(detach));
      place->insert(line("retreat", kHandLink, 1.0, 0.03, 0.08));
      place->insert(allow("forbid hand to touch object", object, links, false));
      t.add(std::move(place));
    }
    auto home = std::make_unique<mtc::stages::MoveTo>("go home", sampling);
    home->setGroup(kArm);
    home->setGoal("home");
    t.add(std::move(home));
  }

  /// Which grasp a solution uses: the one whose pose the hand has when the object gets attached.
  int graspIndex(const mtc::SolutionBase & solution, const PickPlace::Goal & goal) const
  {
    Eigen::Isometry3d hand;
    bool found = false;
    std::function<void(const mtc::SolutionBase &)> visit = [&](const mtc::SolutionBase & s) {
        if (const auto * seq = dynamic_cast<const mtc::SolutionSequence *>(&s)) {
          for (const auto * c : seq->solutions()) {visit(*c);}
        } else if (const auto * w = dynamic_cast<const mtc::WrappedSolution *>(&s)) {
          visit(*w->wrapped());
        } else if (!found && s.creator() && s.creator()->name() == "attach object") {
          hand = s.start()->scene()->getCurrentState().getGlobalLinkTransform(kHandLink);
          found = true;
        }
      };
    visit(solution);
    int best = -1;
    double distance = 1e-2;
    for (size_t i = 0; found && i < goal.grasps.poses.size(); ++i) {
      Eigen::Isometry3d g;
      tf2::fromMsg(goal.grasps.poses[i], g);
      const double d = (g.matrix() - hand.matrix()).norm();
      if (d < distance) {distance = d; best = static_cast<int>(i);}
    }
    return best;
  }

  void run(const std::shared_ptr<GoalHandle> handle)
  {
    const auto goal = handle->get_goal();
    auto result = std::make_shared<PickPlace::Result>();
    result->grasp_index = -1;
    auto say = [&](const std::string & text) {
        auto f = std::make_shared<PickPlace::Feedback>();
        f->state = text;
        handle->publish_feedback(f);
        RCLCPP_INFO(get_logger(), "%s", text.c_str());
      };
    auto finish = [&](bool ok, const std::string & message) {
        result->success = ok;
        result->message = message;
        RCLCPP_INFO(get_logger(), "%s", message.c_str());
        if (handle->is_canceling()) {handle->canceled(result);} else if (ok) {handle->succeed(result);} else {handle->abort(result);}
      };

    clearScene(false);                  // what an earlier run left behind
    moveit::planning_interface::PlanningSceneInterface psi;
    auto objects = goal->obstacles;
    objects.push_back(goal->target);
    if (!psi.applyCollisionObjects(objects)) {return finish(false, "could not update the planning scene");}

    {
      std::lock_guard<std::mutex> lock(mutex_);
      task_ = std::make_unique<mtc::Task>();      // the old task is kept until here, so RViz can still show it
    }
    const auto started = std::chrono::steady_clock::now();
    auto seconds = [&](auto since) {return std::chrono::duration<double>(std::chrono::steady_clock::now() - since).count();};
    bool planned = false;
    try {
      build(*task_, *goal);
      task_->init();
      task_->setTimeout(goal->plan_timeout > 0 ? goal->plan_timeout : 30.0);
      say("planning with " + std::to_string(goal->grasps.poses.size()) + " grasps");
      planned = bool(task_->plan(1));
    } catch (const mtc::InitStageException & e) {
      std::ostringstream s;
      s << e;
      return finish(false, "task setup failed: " + s.str());
    } catch (const std::exception & e) {
      return finish(false, std::string("planning failed: ") + e.what());
    }
    result->plan_seconds = seconds(started);

    task_->stages()->traverseRecursively(
      [&](const mtc::Stage & s, unsigned int depth) {
        std::map<std::string, int> why;
        for (const auto & f : s.failures()) {++why[f->comment()];}
        std::string top;
        int n = 0;
        for (const auto & [text, count] : why) {if (count > n && !text.empty()) {n = count; top = text.substr(0, text.find(char(10)));}}
        result->stage_names.push_back(std::string(2 * depth, ' ') + s.name());
        result->stage_solutions.push_back(s.solutions().size());
        result->stage_failures.push_back(s.numFailures());
        result->stage_comments.push_back(top);
        return true;
      });
    if (!planned) {return finish(false, handle->is_canceling() ? "cancelled" : "no complete plan found");}
    const auto & solution = *task_->solutions().front();
    result->grasp_index = graspIndex(solution, *goal);
    task_->introspection().publishSolution(solution);
    if (!goal->execute) {return finish(true, "planned, not executed");}

    say("executing grasp " + std::to_string(result->grasp_index));
    const auto moving = std::chrono::steady_clock::now();
    const auto code = task_->execute(solution);
    result->execute_seconds = seconds(moving);
    finish(
      code.val == moveit_msgs::msg::MoveItErrorCodes::SUCCESS,
      code.val == moveit_msgs::msg::MoveItErrorCodes::SUCCESS ? "executed" : "execution failed, MoveIt code " + std::to_string(code.val));
  }

  rclcpp_action::Server<PickPlace>::SharedPtr server_;
  rclcpp::CallbackGroup::SharedPtr callbacks_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr recover_;
  std::unique_ptr<mtc::Task> task_;
  std::mutex mutex_;
  std::thread worker_;
  std::atomic<bool> busy_{false};
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<PickPlaceServer>();
  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(node);
  executor.spin();
  rclcpp::shutdown();
}
