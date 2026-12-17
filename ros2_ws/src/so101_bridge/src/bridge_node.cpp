// SO-101 bridge node: ROS 2 topics/services <-> LeRobot hardware server (TCP, protocol v2).
#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <map>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <thread>
#include <tuple>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_srvs/srv/trigger.hpp>

#include "so101_bridge/msg/bridge_status.hpp"
#include "so101_bridge/protocol.hpp"
#include "so101_bridge/srv/set_mode.hpp"
#include "so101_bridge/tcp_line_client.hpp"

using so101::kJointNames;

class BridgeNode : public rclcpp::Node
{
public:
  BridgeNode()
  : Node("so101_bridge")
  {
    host_ = declare_parameter<std::string>("host", "127.0.0.1");
    port_ = declare_parameter<int>("port", 50010);
    const int reconnect_ms = declare_parameter<int>("reconnect_interval_ms", 1000);
    service_timeout_s_ = declare_parameter<double>("service_timeout_s", 3.0);
    const auto pos_topic = declare_parameter<std::string>("position_command_topic", "/so101/command/position");
    const auto vel_topic = declare_parameter<std::string>("velocity_command_topic", "/so101/command/velocity");
    const auto state_topic = declare_parameter<std::string>("state_topic", "/so101/actual_joint_states");
    const auto status_topic = declare_parameter<std::string>("status_topic", "/so101/status");

    // Members, not locals: the node only keeps weak references to callback groups, so
    // a group that goes out of scope silently stops serving its callbacks.
    sub_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    srv_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    timer_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    rclcpp::SubscriptionOptions sub_opts;
    sub_opts.callback_group = sub_group_;

    pos_sub_ = create_subscription<sensor_msgs::msg::JointState>(
      pos_topic, rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::JointState::ConstSharedPtr m) {onCommand(*m, false);}, sub_opts);
    vel_sub_ = create_subscription<sensor_msgs::msg::JointState>(
      vel_topic, rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::JointState::ConstSharedPtr m) {onCommand(*m, true);}, sub_opts);
    state_pub_ = create_publisher<sensor_msgs::msg::JointState>(state_topic, 10);
    status_pub_ = create_publisher<so101_bridge::msg::BridgeStatus>(status_topic, 10);

    set_mode_srv_ = create_service<so101_bridge::srv::SetMode>(
      "/so101/set_mode",
      [this](const std::shared_ptr<so101_bridge::srv::SetMode::Request> req,
      std::shared_ptr<so101_bridge::srv::SetMode::Response> res) {onSetMode(*req, *res);},
      rmw_qos_profile_services_default, srv_group_);
    reset_srv_ = create_service<std_srvs::srv::Trigger>(
      "/so101/reset_fault",
      [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
      std::shared_ptr<std_srvs::srv::Trigger::Response> res) {onReset(*res);},
      rmw_qos_profile_services_default, srv_group_);

    connect_timer_ = create_wall_timer(
      std::chrono::milliseconds(reconnect_ms), [this]() {ensureConnected();}, timer_group_);
    status_timer_ = create_wall_timer(
      std::chrono::milliseconds(100), [this]() {publishStatus();}, timer_group_);
    reader_ = std::thread([this]() {readLoop();});

    RCLCPP_INFO(
      get_logger(), "so101_bridge: position cmd %s, velocity cmd %s, server %s:%d",
      pos_topic.c_str(), vel_topic.c_str(), host_.c_str(), port_);
  }

  ~BridgeNode() override
  {
    running_ = false;
    client_.close();                       // releases the socket even on abnormal shutdown
    if (reader_.joinable()) {reader_.join();}
  }

private:
  void ensureConnected()
  {
    if (client_.isConnected()) {return;}
    std::string error;
    if (client_.connect(host_, port_, error)) {
      RCLCPP_INFO(get_logger(), "Connected to SO-101 hardware server");
    } else {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 3000, "Hardware server unavailable (%s:%d): %s",
        host_.c_str(), port_, error.c_str());
    }
  }

  void onCommand(const sensor_msgs::msg::JointState & msg, bool velocity)
  {
    const auto & values = velocity ? msg.velocity : msg.position;
    const char * what = velocity ? "Velocity" : "Position";
    if (msg.name.size() != kJointNames.size() || values.size() != kJointNames.size()) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 1000,
        "%s command needs six named joints and six values", what);
      return;
    }
    std::array<double, 6> out{};
    std::array<bool, 6> found{};
    for (size_t i = 0; i < msg.name.size(); ++i) {
      size_t j = 0;
      while (j < kJointNames.size() && msg.name[i] != kJointNames[j]) {++j;}
      if (j == kJointNames.size() || found[j] || !std::isfinite(values[i])) {
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 1000,
          "%s command has an unknown/duplicate joint or a non-finite value", what);
        return;
      }
      out[j] = values[i];
      found[j] = true;
    }
    // Latest-wins, never buffered: a stale velocity must not be replayed after a reconnect.
    if (!client_.send(so101::formatVector(velocity ? "V2" : "P2", out))) {
      client_.close();
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000, "%s command dropped: not connected", what);
    }
  }

  // Send a request line and wait for its A2 reply.
  bool request(const std::string & line, const std::string & id, bool & ok, std::string & text)
  {
    {
      std::lock_guard<std::mutex> lock(ack_mutex_);
      acks_.erase(id);
    }
    if (!client_.send(line)) {
      client_.close();
      ok = false;
      text = "not connected to the hardware server";
      return false;
    }
    std::unique_lock<std::mutex> lock(ack_mutex_);
    if (!ack_cv_.wait_for(
        lock, std::chrono::duration<double>(service_timeout_s_),
        [&]() {return acks_.count(id) > 0;}))
    {
      ok = false;
      text = "timed out waiting for the hardware server";
      return false;
    }
    std::tie(ok, text) = acks_[id];
    acks_.erase(id);
    return true;
  }

  void onSetMode(
    const so101_bridge::srv::SetMode::Request & req, so101_bridge::srv::SetMode::Response & res)
  {
    if (req.mode != "position" && req.mode != "velocity") {
      res.success = false;
      res.message = "mode must be 'position' or 'velocity'";
    } else {
      const std::string id = std::to_string(++request_id_);
      res.success = false;
      request("M2 " + id + " " + req.mode + "\n", id, res.success, res.message);
    }
    res.active_mode = so101::modeName(latest().mode);
    RCLCPP_INFO(
      get_logger(), "set_mode(%s): %s (%s)", req.mode.c_str(),
      res.success ? "ok" : "FAILED", res.message.c_str());
  }

  void onReset(std_srvs::srv::Trigger::Response & res)
  {
    const std::string id = std::to_string(++request_id_);
    res.success = false;
    request("R2 " + id + "\n", id, res.success, res.message);
  }

  so101::State latest()
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    return state_;
  }

  void readLoop()
  {
    while (running_) {
      if (!client_.isConnected()) {
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
        continue;
      }
      const auto line = client_.readLine();
      if (!line) {continue;}
      std::istringstream in(*line);
      std::string tag;
      in >> tag;
      if (tag == "S2") {
        handleState(in);
      } else if (tag == "A2") {
        std::string id, verdict, text;
        in >> id >> verdict;
        std::getline(in, text);
        if (!text.empty() && text[0] == ' ') {text.erase(0, 1);}
        std::lock_guard<std::mutex> lock(ack_mutex_);
        acks_[id] = {verdict == "ok", text};
        ack_cv_.notify_all();
      } else if (tag == "E2") {
        handleEvent(in);
      } else if (tag == "L2") {
        handleLimits(in);
      }
    }
  }

  void handleState(std::istringstream & in)
  {
    auto st = so101::parseState(in);  // `in` is positioned right after the tag
    if (!st) {return;}
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      state_ = *st;
    }
    sensor_msgs::msg::JointState js;
    js.header.stamp = now();
    for (size_t i = 0; i < kJointNames.size(); ++i) {
      js.name.emplace_back(kJointNames[i]);
      js.position.push_back(st->pos[i]);
      js.effort.push_back(st->cur_ma[i] / 1000.0);  // amperes
    }
    state_pub_->publish(js);
  }

  void handleEvent(std::istringstream & in)
  {
    double t;
    std::string level, text;
    in >> t >> level;
    std::getline(in, text);
    if (!text.empty() && text[0] == ' ') {text.erase(0, 1);}
    if (level == "error") {
      RCLCPP_ERROR(get_logger(), "[server] %s", text.c_str());
    } else if (level == "warn") {
      RCLCPP_WARN(get_logger(), "[server] %s", text.c_str());
    } else {
      RCLCPP_INFO(get_logger(), "[server] %s", text.c_str());
    }
  }

  void handleLimits(std::istringstream & in)
  {
    double t;
    in >> t;
    std::array<std::array<double, 6>, 5> v{};
    for (auto & row : v) {for (auto & x : row) {in >> x;}}
    constexpr double kDeg = 180.0 / M_PI;
    for (size_t i = 0; i < 6; ++i) {
      RCLCPP_INFO(
        get_logger(), "  %-14s hard [%7.1f, %7.1f] deg  soft [%7.1f, %7.1f] deg  I<=%.0f mA",
        kJointNames[i], v[0][i] * kDeg, v[1][i] * kDeg, v[2][i] * kDeg, v[3][i] * kDeg, v[4][i]);
    }
  }

  void publishStatus()
  {
    so101_bridge::msg::BridgeStatus s;
    s.header.stamp = now();
    const auto st = latest();
    s.connected = client_.isConnected();
    s.mode = s.connected ? so101::modeName(st.mode) : "unknown";
    s.fault_code = static_cast<uint8_t>(st.fault);
    s.fault_text = so101::faultText(st.fault);
    s.soft_limit_mask = static_cast<uint8_t>(st.mask);
    for (size_t i = 0; i < kJointNames.size(); ++i) {
      s.joint_names.emplace_back(kJointNames[i]);
      s.current_ma.push_back(st.cur_ma[i]);
    }
    status_pub_->publish(s);
  }

  std::string host_;
  int port_{50010};
  double service_timeout_s_{3.0};
  std::atomic<int> request_id_{0};
  std::atomic<bool> running_{true};
  TcpLineClient client_;

  std::mutex state_mutex_;
  so101::State state_;
  std::mutex ack_mutex_;
  std::condition_variable ack_cv_;
  std::map<std::string, std::pair<bool, std::string>> acks_;

  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr pos_sub_, vel_sub_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr state_pub_;
  rclcpp::Publisher<so101_bridge::msg::BridgeStatus>::SharedPtr status_pub_;
  rclcpp::Service<so101_bridge::srv::SetMode>::SharedPtr set_mode_srv_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr reset_srv_;
  rclcpp::CallbackGroup::SharedPtr sub_group_, srv_group_, timer_group_;
  rclcpp::TimerBase::SharedPtr connect_timer_, status_timer_;
  std::thread reader_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<BridgeNode>();
  rclcpp::executors::MultiThreadedExecutor exec(rclcpp::ExecutorOptions(), 3);
  exec.add_node(node);
  exec.spin();
  node.reset();
  rclcpp::shutdown();
  return 0;
}
