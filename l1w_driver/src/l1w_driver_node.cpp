#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cstring>
#include <exception>
#include <functional>
#include <future>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "diagnostic_msgs/msg/diagnostic_status.hpp"
#include "diagnostic_msgs/msg/key_value.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "geometry_msgs/msg/vector3_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/battery_state.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_msgs/msg/float32_multi_array.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "tf2_ros/transform_broadcaster.hpp"

#include "l1w_driver/command_map.hpp"
#include "l1w_driver/contract.hpp"
#include "l1w_driver/srv/set_wifi.hpp"
#include "l1w_pile_bridge/protocol.hpp"
#include "zsibot_sdk/zsibot_api.h"  // never `using namespace zsibot`: float32_t clashes on aarch64

namespace l1w_driver
{
using Trigger = std_srvs::srv::Trigger;
using SetWifi = l1w_driver::srv::SetWifi;
using Clock = std::chrono::steady_clock;
using DiagStatus = diagnostic_msgs::msg::DiagnosticStatus;

namespace
{
const std::array<float, 14> kNoButtons{};
const std::array<float, 4> kZeroSticks{};

/// Seconds on the steady clock.
double steady_seconds()
{
  return std::chrono::duration<double>(Clock::now().time_since_epoch()).count();
}

/// Default joint names in SDK order: legs [LF, RF, LR, RR] x joints [abad, hip, knee, foot].
std::vector<std::string> default_joint_names()
{
  std::vector<std::string> names;
  for (const char * leg : {"fbl", "far", "rbl", "rar"}) {
    for (const char * joint : {"abad", "hip", "knee", "foot"}) {
      names.push_back(std::string(leg) + "_" + joint + "_joint");
    }
  }
  return names;
}
}  // namespace

class L1wDriverNode : public rclcpp::Node
{
public:
  /// Declare parameters, set up all ROS interfaces and connect to the SDK in the background.
  L1wDriverNode()
  : Node("l1w_driver_node")
  {
    const auto ip = declare_parameter<std::string>("robot_ip", "192.168.234.1");
    const auto send_port = declare_parameter<int>("send_port", 8081);
    const auto recv_port = declare_parameter<int>("recv_port", 8080);

    sticks_.full_scale.vx = declare_parameter<double>("stick_max_vx", 1.0);
    sticks_.full_scale.vy = declare_parameter<double>("stick_max_vy", 0.5);
    sticks_.full_scale.wz = declare_parameter<double>("stick_max_wz", 1.5);
    // the driver's clamp (contract names); by default the velocity of a full stick
    sticks_.max.vx = declare_parameter<double>("max_vx", sticks_.full_scale.vx);
    sticks_.max.vy = declare_parameter<double>("max_vy", sticks_.full_scale.vy);
    sticks_.max.wz = declare_parameter<double>("max_wz", sticks_.full_scale.wz);
    setup_stick_axes();
    cmd_timeout_ = declare_parameter<double>("cmd_timeout", 0.5);
    // no packet from the robot for this long -> link lost; the SDK cannot tell sooner than 5 s
    state_timeout_ = declare_parameter<double>("state_timeout", kSdkLinkTimeout);
    if (state_timeout_ < kSdkLinkTimeout) {
      RCLCPP_WARN(
        get_logger(), "state_timeout %.1f s: the zsibot SDK reports a lost link after %.1f s "
        "without a packet, so the link counts as lost after %.1f s", state_timeout_,
        kSdkLinkTimeout, effective_link_timeout(state_timeout_));
    }
    release_to_remote_ = declare_parameter<bool>("release_to_remote_on_exit", true);
    // the SDK reports no charger state over UDP: charging is read from the battery current
    charging_sign_ = declare_parameter<int>("charging_current_sign", 1) < 0 ? -1 : 1;
    charging_threshold_ = declare_parameter<double>("charging_current_threshold", 0.2);
    // the charging pile through l1w_pile_bridge on the motion computer: charge_state, dock, undock
    pile_enabled_ = declare_parameter<bool>("charge_pile_bridge", false);
    pile_ip_ = declare_parameter<std::string>("pile_bridge_ip", "192.168.234.1");
    pile_command_port_ = declare_parameter<int>("pile_command_port", 8090);
    pile_state_port_ = declare_parameter<int>("pile_state_port", 8091);
    pile_timeout_ = declare_parameter<double>("pile_timeout", 2.0);
    lie_down_timeout_ = declare_parameter<double>("lie_down_timeout", 10.0);
    dock_timeout_ = declare_parameter<double>("dock_timeout", 60.0);
    undock_settle_ = declare_parameter<double>("undock_settle", 3.0);
    undock_timeout_ = declare_parameter<double>("undock_timeout", 15.0);
    auto_control_right_ = declare_parameter<bool>("auto_control_right", true);
    control_retry_s_ = declare_parameter<double>("control_right_retry", 1.0);

    odom_frame_ = declare_parameter<std::string>("odom_frame", "odom");
    base_frame_ = declare_parameter<std::string>("base_frame", "base_link");
    imu_frame_ = declare_parameter<std::string>("imu_frame", base_frame_);
    // the estimator owns odom -> base; the SDK odometry is published without TF by default
    publish_tf_ = declare_parameter<bool>("publish_tf", false);

    const auto control_rate = declare_parameter<double>("control_frequency", 50.0);
    const auto fast_rate = declare_parameter<double>("fast_state_rate", 50.0);
    const auto slow_rate = declare_parameter<double>("slow_state_rate", 1.0);

    joint_names_ =
      declare_parameter<std::vector<std::string>>("joint_names", default_joint_names());
    if (joint_names_.size() != 16) {
      RCLCPP_WARN(get_logger(), "joint_names must have 16 entries, using defaults");
      joint_names_ = default_joint_names();
    }

    diag_name_ = diagnostic_name(get_namespace());

    main_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    estop_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);

    setup_publishers();
    setup_cmd_vel();
    setup_command_services();
    setup_wifi_service();
    if (pile_enabled_) {
      setup_pile();
    }

    control_timer_ = make_timer(control_rate, [this] {control_loop();});
    fast_timer_ = make_timer(fast_rate, [this] {publish_fast();});
    slow_timer_ = make_timer(slow_rate, [this] {publish_slow();});

    start_connect(ip, static_cast<uint32_t>(send_port), static_cast<uint32_t>(recv_port));
    RCLCPP_INFO(
      get_logger(), "l1w_driver -> %s:%d (recv :%d), waiting for the robot", ip.c_str(),
      static_cast<int>(send_port), static_cast<int>(recv_port));
  }

  /// Zero the joystick and close the SDK, within the contract's 2 s.
  ~L1wDriverNode() override
  {
    shutdown_sdk();
    if (pile_sock_ >= 0) {
      close(pile_sock_);
    }
  }

private:
  /// Create the SDK client on its own thread: its constructor blocks until the motion computer
  /// answers ("model is empty, please wait.."), so the node publishes diagnostics meanwhile.
  void start_connect(const std::string & ip, uint32_t send_port, uint32_t recv_port)
  {
    auto slot = slot_;
    connect_thread_ = std::thread(
      [slot, ip, send_port, recv_port] {
        // the SDK throws when it cannot open its sockets (e.g. the port is in use): report it
        // in diagnostics and try again, instead of ending the driver
        while (!slot->stop) {
          try {
            auto exec = std::make_shared<zsibot::ZsibotExecutor>(
              zsibot::Role::ROLE_SDK, ip, send_port, recv_port);
            std::lock_guard<std::mutex> lk(slot->mtx);
            slot->exec = std::move(exec);
            slot->error.clear();
            return;
          } catch (const std::exception & e) {
            std::lock_guard<std::mutex> lk(slot->mtx);
            slot->error = e.what();
          }
          for (int i = 0; i < 50 && !slot->stop; ++i) {
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
          }
        }
      });
  }

  /// Take the SDK client once the connect thread has made it; true when there is one.
  bool adopt_sdk()
  {
    if (sdk_ready()) {
      return true;
    }
    {
      std::lock_guard<std::mutex> lk(slot_->mtx);
      if (!slot_->exec) {
        return false;
      }
      exec_ = slot_->exec;
    }
    sdk_ready_.store(true, std::memory_order_release);
    RCLCPP_INFO(get_logger(), "robot answered: %s", model_name(exec_->GetModel()));
    return true;
  }

  /// True once the SDK client exists; exec_ is set before and never changes after.
  bool sdk_ready() const
  {
    return sdk_ready_.load(std::memory_order_acquire);
  }

  /// True while the robot sends state (link_ok_ from the control loop).
  bool link_ok() const
  {
    return sdk_ready() && link_ok_.load(std::memory_order_acquire);
  }

  /// Send zero, hand control back to the vendor remote (release_to_remote_on_exit), then close
  /// the SDK client; a client still waiting for the robot is left to the process exit, a
  /// destructor that hangs is given up after 1 s. Everything stays within the contract's 2 s.
  void shutdown_sdk()
  {
    slot_->stop = true;
    if (sdk_ready()) {
      exec_->SetRemote(kZeroSticks, kNoButtons);
      std::this_thread::sleep_for(std::chrono::milliseconds(100));  // let the send thread flush
      if (release_to_remote_) {
        if (link_ok()) {
          // best effort: one request, not confirmed (the robot answers in its function_mode)
          exec_->SetCmd(zsibot::CmdCode::CMD_REMOTE_CONTROL_RIGHT);
          std::this_thread::sleep_for(std::chrono::milliseconds(100));
          RCLCPP_INFO(
            get_logger(),
            "shutdown: zero sent, control handed back to the vendor remote");
        } else {
          RCLCPP_WARN(get_logger(), "shutdown: no link to the robot, control not handed back");
        }
      }
    }
    std::shared_ptr<zsibot::ZsibotExecutor> exec;
    {
      std::lock_guard<std::mutex> lk(slot_->mtx);
      exec = std::move(slot_->exec);
    }
    if (connect_thread_.joinable()) {
      if (exec) {
        connect_thread_.join();  // done: it set the client
      } else {
        connect_thread_.detach();  // still in the SDK constructor, which cannot be interrupted
      }
    }
    exec_.reset();
    if (!exec) {
      return;
    }
    std::promise<void> closed;
    auto closed_future = closed.get_future();
    std::thread closer(
      [exec = std::move(exec), closed = std::move(closed)]() mutable {
        exec.reset();
        closed.set_value();
      });
    if (closed_future.wait_for(std::chrono::seconds(1)) == std::future_status::ready) {
      closer.join();
    } else {
      closer.detach();
    }
  }

  /// Create a wall timer at `rate_hz` in the main callback group.
  rclcpp::TimerBase::SharedPtr make_timer(double rate_hz, std::function<void()> cb)
  {
    return create_wall_timer(std::chrono::duration<double>(1.0 / rate_hz), cb, main_group_);
  }

  /// Joystick channels of yaw and lateral motion, and their directions.
  ///
  /// The SDK documents [forward, rotation, left/right, head], but the L1W turns on channel 2
  /// and strafes on channel 1, so that is the default; both stay configurable.
  void setup_stick_axes()
  {
    auto yaw = declare_parameter<int>("stick_yaw_axis", 2);
    auto lateral = declare_parameter<int>("stick_lateral_axis", 1);
    const bool valid = (yaw == 1 && lateral == 2) || (yaw == 2 && lateral == 1);
    if (!valid) {
      RCLCPP_WARN(
        get_logger(),
        "stick_yaw_axis / stick_lateral_axis must be 1 and 2 (got %d, %d), using 2 and 1",
        static_cast<int>(yaw), static_cast<int>(lateral));
      yaw = 2;
      lateral = 1;
    }
    sticks_.yaw_axis = static_cast<std::size_t>(yaw);
    sticks_.lateral_axis = static_cast<std::size_t>(lateral);
    sticks_.yaw_sign = declare_parameter<bool>("stick_invert_yaw", false) ? -1.0F : 1.0F;
    sticks_.lateral_sign = declare_parameter<bool>("stick_invert_lateral", false) ? -1.0F : 1.0F;
    // in the journal, so a robot running an older driver (no such line) is easy to spot
    RCLCPP_INFO(
      get_logger(),
      "cmd_vel -> joystick: forward on channel 0, yaw on %zu%s, lateral on %zu%s; "
      "clamp %.2f m/s, %.2f m/s, %.2f rad/s",
      sticks_.yaw_axis, sticks_.yaw_sign < 0.0F ? " (inverted)" : "",
      sticks_.lateral_axis, sticks_.lateral_sign < 0.0F ? " (inverted)" : "",
      sticks_.max.vx, sticks_.max.vy, sticks_.max.wz);
  }

  /// Create all state publishers.
  void setup_publishers()
  {
    imu_pub_ = create_publisher<sensor_msgs::msg::Imu>("imu", 10);
    rpy_pub_ = create_publisher<geometry_msgs::msg::Vector3Stamped>("imu/rpy", 10);
    odom_pub_ = create_publisher<nav_msgs::msg::Odometry>("odom", 10);
    world_vel_pub_ =
      create_publisher<geometry_msgs::msg::Vector3Stamped>("odom/world_velocity", 10);
    joint_pub_ = create_publisher<sensor_msgs::msg::JointState>("joint_states", 10);
    motor_temp_pub_ = create_publisher<std_msgs::msg::Float32MultiArray>("motor_temperature", 10);
    battery_pub_ = create_publisher<sensor_msgs::msg::BatteryState>("battery", 10);
    diag_pub_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>("diagnostics", 10);
    if (publish_tf_) {
      tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
    }
  }

  /// Subscribe to cmd_vel and cache the latest command.
  void setup_cmd_vel()
  {
    rclcpp::SubscriptionOptions opts;
    opts.callback_group = main_group_;
    cmd_vel_sub_ = create_subscription<geometry_msgs::msg::Twist>(
      "cmd_vel", 10,
      [this](geometry_msgs::msg::Twist::SharedPtr msg) {
        std::lock_guard<std::mutex> lk(cmd_mtx_);
        last_cmd_ = *msg;
        last_cmd_time_ = Clock::now();
        have_cmd_ = true;
      },
      opts);
  }

  /// Create one Trigger service per SDK command; emergency_stop gets its own callback group.
  void setup_command_services()
  {
    for (const auto & entry : command_map()) {
      const std::string name = entry.first;
      const bool is_estop = (name == "emergency_stop");
      command_srvs_.push_back(
        create_service<Trigger>(
          name,
          [this, name](const Trigger::Request::SharedPtr, Trigger::Response::SharedPtr res) {
            res->success = send_command(name, res->message);
          },
          rmw_qos_profile_services_default, is_estop ? estop_group_ : main_group_));
    }
  }

  /// Create the set_wifi service.
  void setup_wifi_service()
  {
    set_wifi_srv_ = create_service<SetWifi>(
      "set_wifi",
      [this](const std::shared_ptr<SetWifi::Request> req, std::shared_ptr<SetWifi::Response> res) {
        if (!link_ok()) {
          res->success = false;
          res->message = "rejected: no link to the robot";
          return;
        }
        zsibot::WifiInfo info;
        info.ssid = req->ssid;
        info.password = req->password;
        exec_->SetWifi(info);
        res->success = true;
        res->message = "sent, check diagnostics wifi_result_ok for the outcome";
      },
      rmw_qos_profile_services_default, main_group_);
  }

  /// Send a named command to the robot; returns false if unknown or disconnected.
  bool send_command(const std::string & name, std::string & res_msg)
  {
    const auto & map = command_map();
    const auto it = map.find(name);
    if (it == map.end()) {
      RCLCPP_WARN(get_logger(), "unknown command '%s'", name.c_str());
      res_msg = "rejected: unknown command";
      return false;
    }
    if (!link_ok()) {
      RCLCPP_WARN(get_logger(), "no link to the robot, dropping '%s'", name.c_str());
      res_msg = "rejected: no link to the robot";
      return false;
    }
    const bool is_estop = (name == "emergency_stop");
    const bool is_right = is_control_right_command(name);
    if (is_estop) {
      std::lock_guard<std::mutex> lk(cmd_mtx_);
      have_cmd_ = false;
    }
    if (!is_estop && !is_right && !has_sdk_control()) {
      res_msg = std::string("rejected: function_mode=") +
        function_mode_name(exec_->GetFunctionMode()) + ", call control_right first";
      RCLCPP_WARN(get_logger(), "%s (%s)", res_msg.c_str(), name.c_str());
      return false;
    }
    exec_->SetCmd(it->second);
    if (takes_sdk_control(name)) {
      control_requested_ = true;
      last_right_req_ = Clock::now();
    }
    RCLCPP_INFO(get_logger(), "cmd -> %s", name.c_str());
    res_msg = "sent: " + name;
    return true;
  }

  /// True when the robot reports SDK as the active function mode.
  bool has_sdk_control() const
  {
    return exec_->GetFunctionMode() == zsibot::FunctionMode::FM_SDK;
  }

  /// Watch the link: up while the SDK's IsConnected() (a packet within 5 s) holds, lost after
  /// effective_link_timeout(state_timeout). On loss: drop the command, ask for control again
  /// once the robot is back.
  bool update_link()
  {
    const double now = steady_seconds();
    link_.observe(exec_->IsConnected(), now);
    const bool ok = link_.up(now, state_timeout_);
    if (ok != link_ok_.load(std::memory_order_relaxed)) {
      if (ok) {
        RCLCPP_INFO(
          get_logger(), "link to the robot up, function_mode=%s",
          function_mode_name(exec_->GetFunctionMode()));
      } else {
        RCLCPP_ERROR(
          get_logger(), "no packet from the robot for %.1f s: commanding zero, reconnecting",
          effective_link_timeout(state_timeout_));
        {
          std::lock_guard<std::mutex> lk(cmd_mtx_);
          have_cmd_ = false;
        }
        control_requested_ = false;
        control_confirmed_ = false;
      }
      link_ok_.store(ok, std::memory_order_release);
    }
    return ok;
  }

  /// Request SDK control once per connection; retry until the robot confirms, then stop so the
  /// handheld remote can still take over.
  void ensure_control_right()
  {
    if (has_sdk_control()) {
      if (!control_confirmed_) {
        RCLCPP_INFO(get_logger(), "SDK control right confirmed");
      }
      control_confirmed_ = true;
      return;
    }
    if (control_confirmed_) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "control taken by %s, call control_right to take it back",
        function_mode_name(exec_->GetFunctionMode()));
      return;
    }
    if (!auto_control_right_) {
      return;
    }
    const double since = std::chrono::duration<double>(Clock::now() - last_right_req_).count();
    if (!control_requested_ || since > control_retry_s_) {
      exec_->SetCmd(zsibot::CmdCode::CMD_SDK_CONTROL_RIGHT);
      control_requested_ = true;
      last_right_req_ = Clock::now();
      RCLCPP_INFO(
        get_logger(), "requesting SDK control right (function_mode=%s)",
        function_mode_name(exec_->GetFunctionMode()));
    }
  }

  /// Open the pile bridge socket, publish charge_state and offer dock, undock, pile_returning.
  /// The contract has dock and undock only where charge_state exists: only with the bridge.
  void setup_pile()
  {
    pile_sock_ = socket(AF_INET, SOCK_DGRAM, 0);
    sockaddr_in local{};
    local.sin_family = AF_INET;
    local.sin_addr.s_addr = htonl(INADDR_ANY);
    local.sin_port = htons(static_cast<uint16_t>(pile_state_port_));
    pile_addr_.sin_family = AF_INET;
    pile_addr_.sin_port = htons(static_cast<uint16_t>(pile_command_port_));
    if (pile_sock_ < 0 ||
      bind(pile_sock_, reinterpret_cast<sockaddr *>(&local), sizeof(local)) < 0 ||
      fcntl(pile_sock_, F_SETFL, O_NONBLOCK) < 0 ||
      inet_pton(AF_INET, pile_ip_.c_str(), &pile_addr_.sin_addr) != 1)
    {
      RCLCPP_ERROR(
        get_logger(), "charge pile bridge: cannot use :%d or bridge ip %s (%s)",
        static_cast<int>(pile_state_port_), pile_ip_.c_str(), std::strerror(errno));
    }
    charge_state_pub_ = create_publisher<std_msgs::msg::String>(
      "charge_state", rclcpp::QoS(1).transient_local().reliable());
    const auto add = [this](const std::string & name, std::function<bool(std::string &)> fn) {
        pile_srvs_.push_back(
          create_service<Trigger>(
            name,
            [fn](const Trigger::Request::SharedPtr, Trigger::Response::SharedPtr res) {
              res->success = fn(res->message);
            },
            rmw_qos_profile_services_default, main_group_));
      };
    add("dock", [this](std::string & msg) {return dock(msg);});
    add("undock", [this](std::string & msg) {return undock(msg);});
    add("pile_returning", [this](std::string & msg) {return pile_returning(msg);});
    pile_timer_ = make_timer(20.0, [this] {pile_loop();});
    publish_charge_state("error");  // until the bridge reports
    RCLCPP_INFO(
      get_logger(), "charge pile bridge %s:%d, state on :%d", pile_ip_.c_str(),
      static_cast<int>(pile_command_port_), static_cast<int>(pile_state_port_));
  }

  /// True while the bridge reported within pile_timeout and the pile's link is up.
  bool pile_up() const
  {
    return have_pile_state_ && pile_state_.connected &&
           steady_seconds() - pile_state_s_ < pile_timeout_;
  }

  /// Ask the bridge to repeat `state` to the pile (resent until the bridge reports it).
  void set_dog_state(l1w_pile_bridge::DogState state)
  {
    dog_state_ = state;
    send_dog_state();
  }

  void send_dog_state()
  {
    if (!dog_state_ || pile_sock_ < 0) {
      return;
    }
    const auto text = l1w_pile_bridge::encode_command({*dog_state_, ++pile_cmd_id_});
    sendto(
      pile_sock_, text.data(), text.size(), 0, reinterpret_cast<sockaddr *>(&pile_addr_),
      sizeof(pile_addr_));
    dog_state_sent_s_ = steady_seconds();
  }

  /// dock: on the pad (Dharma's docking calls it as its charge hook), sit down; once down,
  /// tell the pile lying_down, which then checks the contacts and charges.
  bool dock(std::string & msg)
  {
    if (!pile_up()) {
      msg = "rejected: no charge pile bridge or pile";
      return false;
    }
    if (!send_command("sit_down", msg)) {
      return false;  // refused at once (no link, no control): charge_state unchanged
    }
    tracker_.dock(steady_seconds());
    lie_down_pending_ = true;
    lie_down_since_s_ = steady_seconds();
    msg = "sitting down; lying_down goes to the pile once the dog is down";
    RCLCPP_INFO(get_logger(), "dock: %s", msg.c_str());
    return true;
  }

  /// undock: tell the pile unknown (its power goes off), then stand up.
  bool undock(std::string & msg)
  {
    lie_down_pending_ = false;
    if (pile_up()) {
      set_dog_state(l1w_pile_bridge::DogState::kUnknown);
    } else {
      RCLCPP_WARN(get_logger(), "undock: no pile bridge, the pile is not told");
    }
    tracker_.undock(steady_seconds());
    if (!send_command("stand_up", msg)) {
      msg = "pile told unknown, but stand_up " + msg;
      return false;
    }
    msg = "pile told unknown, standing up";
    RCLCPP_INFO(get_logger(), "undock: %s", msg.c_str());
    return true;
  }

  /// pile_returning: the pile lights its tag and keeps its power off (before a docking run).
  bool pile_returning(std::string & msg)
  {
    if (!pile_up()) {
      msg = "rejected: no charge pile bridge or pile";
      return false;
    }
    set_dog_state(l1w_pile_bridge::DogState::kReturning);
    msg = "pile told returning";
    return true;
  }

  /// Read the bridge, send lying_down once the dog is down, resend the dog state until the
  /// bridge reports it, and publish charge_state on a change.
  void pile_loop()
  {
    const double now = steady_seconds();
    char buf[1024];
    sockaddr_in src{};
    socklen_t len = sizeof(src);
    ssize_t n = 0;
    while (pile_sock_ >= 0 &&
      (n = recvfrom(
        pile_sock_, buf, sizeof(buf), 0, reinterpret_cast<sockaddr *>(&src), &len)) > 0)
    {
      len = sizeof(src);
      if (src.sin_addr.s_addr != pile_addr_.sin_addr.s_addr) {
        continue;
      }
      const std::string text(buf, static_cast<std::size_t>(n));
      if (const auto state = l1w_pile_bridge::decode_state(text)) {
        pile_state_ = *state;
        pile_state_s_ = now;
        have_pile_state_ = true;
      } else if (const auto ack = l1w_pile_bridge::decode_ack(text)) {
        if (!ack->ok) {
          RCLCPP_WARN(get_logger(), "pile bridge refused a command: %s", ack->error.c_str());
        }
      }
    }
    if (lie_down_pending_) {
      if (link_ok() && exec_->GetControlMode() == zsibot::ControlMode::CM_SIT_DOWN) {
        lie_down_pending_ = false;
        set_dog_state(l1w_pile_bridge::DogState::kLyingDown);
        RCLCPP_INFO(get_logger(), "dock: the dog is down, pile told lying_down");
      } else if (now - lie_down_since_s_ > lie_down_timeout_) {
        lie_down_pending_ = false;
        tracker_.fail(now);
        RCLCPP_ERROR(
          get_logger(), "dock: the dog did not sit down within %.0f s", lie_down_timeout_);
      }
    }
    if (dog_state_ && have_pile_state_ && pile_state_.dog_state != dog_state_ &&
      now - dog_state_sent_s_ > 0.5)
    {
      send_dog_state();
    }
    const bool bridge_up = have_pile_state_ && now - pile_state_s_ < pile_timeout_;
    publish_charge_state(
      tracker_.update(
        {bridge_up, pile_state_.connected, pile_state_.charging}, now, dock_timeout_,
        undock_settle_, undock_timeout_));
  }

  void publish_charge_state(const std::string & state)
  {
    if (state == charge_state_) {
      return;
    }
    charge_state_ = state;
    std_msgs::msg::String m;
    m.data = state;
    charge_state_pub_->publish(m);
    RCLCPP_INFO(get_logger(), "charge_state: %s", state.c_str());
  }

  /// Forward the latest cmd_vel as joystick input; send zero when it is stale or the link lost.
  void control_loop()
  {
    if (!adopt_sdk()) {
      return;
    }
    if (!update_link()) {
      exec_->SetRemote(kZeroSticks, kNoButtons);
      return;
    }
    ensure_control_right();
    if (!has_sdk_control()) {
      return;
    }
    std::array<float, 4> joy{0.F, 0.F, 0.F, 0.F};  // [forward, see setup_stick_axes, head]
    {
      std::lock_guard<std::mutex> lk(cmd_mtx_);
      const double age = std::chrono::duration<double>(Clock::now() - last_cmd_time_).count();
      if (have_cmd_ && age < cmd_timeout_) {
        joy = velocity_to_sticks(
          {last_cmd_.linear.x, last_cmd_.linear.y, last_cmd_.angular.z}, sticks_);
      }
    }
    exec_->SetRemote(joy, kNoButtons);
  }

  /// Publish high-rate state: IMU, odometry, joints and motor temperatures.
  void publish_fast()
  {
    if (!link_ok()) {
      return;
    }
    const auto stamp = get_clock()->now();
    const auto imu = publish_imu(stamp);
    publish_odom(stamp, imu.orientation);
    publish_joints(stamp);

    std_msgs::msg::Float32MultiArray temp;
    const auto motor_temp = exec_->GetMotorTemp();
    temp.data.assign(motor_temp.begin(), motor_temp.end());
    motor_temp_pub_->publish(temp);
  }

  /// Publish IMU and RPY; returns the IMU message for reuse.
  sensor_msgs::msg::Imu publish_imu(const rclcpp::Time & stamp)
  {
    const auto q = exec_->GetQuaternion();  // [w, x, y, z]
    const auto rpy = exec_->GetRPY();
    const auto gyro = exec_->GetBodyGyro();
    const auto acc = exec_->GetBodyAcc();

    sensor_msgs::msg::Imu imu;
    imu.header.stamp = stamp;
    imu.header.frame_id = imu_frame_;
    imu.orientation.w = q[0];
    imu.orientation.x = q[1];
    imu.orientation.y = q[2];
    imu.orientation.z = q[3];
    imu.angular_velocity.x = gyro[0];
    imu.angular_velocity.y = gyro[1];
    imu.angular_velocity.z = gyro[2];
    imu.linear_acceleration.x = acc[0];
    imu.linear_acceleration.y = acc[1];
    imu.linear_acceleration.z = acc[2];
    imu_pub_->publish(imu);

    geometry_msgs::msg::Vector3Stamped rpy_msg;
    rpy_msg.header = imu.header;
    rpy_msg.vector.x = rpy[0];
    rpy_msg.vector.y = rpy[1];
    rpy_msg.vector.z = rpy[2];
    rpy_pub_->publish(rpy_msg);
    return imu;
  }

  /// Publish SDK odometry (TF odom -> base only with publish_tf) and world-frame velocity.
  void publish_odom(const rclcpp::Time & stamp, const geometry_msgs::msg::Quaternion & orientation)
  {
    const auto pos = exec_->GetPosition();
    const auto body_vel = exec_->GetBodyVelocity();
    const auto world_vel = exec_->GetWorldVelocity();
    const auto gyro = exec_->GetBodyGyro();

    nav_msgs::msg::Odometry odom;
    odom.header.stamp = stamp;
    odom.header.frame_id = odom_frame_;
    odom.child_frame_id = base_frame_;
    odom.pose.pose.position.x = pos[0];
    odom.pose.pose.position.y = pos[1];
    odom.pose.pose.position.z = pos[2];
    odom.pose.pose.orientation = orientation;
    odom.twist.twist.linear.x = body_vel[0];
    odom.twist.twist.linear.y = body_vel[1];
    odom.twist.twist.linear.z = body_vel[2];
    odom.twist.twist.angular.x = gyro[0];
    odom.twist.twist.angular.y = gyro[1];
    odom.twist.twist.angular.z = gyro[2];
    odom.pose.covariance = odom_pose_covariance();
    odom.twist.covariance = odom_twist_covariance();
    odom_pub_->publish(odom);

    if (tf_broadcaster_) {
      geometry_msgs::msg::TransformStamped tf;
      tf.header = odom.header;
      tf.child_frame_id = base_frame_;
      tf.transform.translation.x = odom.pose.pose.position.x;
      tf.transform.translation.y = odom.pose.pose.position.y;
      tf.transform.translation.z = odom.pose.pose.position.z;
      tf.transform.rotation = odom.pose.pose.orientation;
      tf_broadcaster_->sendTransform(tf);
    }

    geometry_msgs::msg::Vector3Stamped wv;
    wv.header.stamp = stamp;
    wv.header.frame_id = odom_frame_;
    wv.vector.x = world_vel[0];
    wv.vector.y = world_vel[1];
    wv.vector.z = world_vel[2];
    world_vel_pub_->publish(wv);
  }

  /// Publish joint states; SDK arrays are per joint type, each [LF, RF, LR, RR].
  void publish_joints(const rclcpp::Time & stamp)
  {
    const std::array<std::array<float, 4>, 4> pos{
      exec_->GetLegAbadJoint(), exec_->GetLegHipJoint(),
      exec_->GetLegKneeJoint(), exec_->GetLegFootJoint()};
    const std::array<std::array<float, 4>, 4> vel{
      exec_->GetLegAbadJointVel(), exec_->GetLegHipJointVel(),
      exec_->GetLegKneeJointVel(), exec_->GetLegFootJointVel()};
    const std::array<std::array<float, 4>, 4> eff{
      exec_->GetLegAbadJointTorque(), exec_->GetLegHipJointTorque(),
      exec_->GetLegKneeJointTorque(), exec_->GetLegFootJointTorque()};

    sensor_msgs::msg::JointState js;
    js.header.stamp = stamp;
    js.name = joint_names_;
    for (size_t leg = 0; leg < 4; ++leg) {
      for (size_t j = 0; j < 4; ++j) {
        js.position.push_back(pos[j][leg]);
        js.velocity.push_back(vel[j][leg]);
        js.effort.push_back(eff[j][leg]);
      }
    }
    joint_pub_->publish(js);
  }

  /// Publish low-rate state: diagnostics (always, also without the robot) and battery.
  void publish_slow()
  {
    const bool connected = link_ok();
    bool control_held = false;
    std::string mode;
    std::string model;
    std::string firmware;
    std::vector<zsibot::FaultInfo> faults;
    if (sdk_ready()) {
      control_held = connected && has_sdk_control();
      mode = std::string(function_mode_name(exec_->GetFunctionMode())) + "/" +
        control_mode_name(exec_->GetControlMode());
      model = model_name(exec_->GetModel());
      const auto ver = exec_->GetVersion();
      firmware = "mc " + ver.mc_version + ", task " + ver.dog_task_version;
      if (connected) {
        faults = exec_->GetFaultInfo();
      }
    }
    std::string fault_text;
    for (const auto & f : faults) {
      fault_text += (fault_text.empty() ? "" : "; ") + f.module + "/" + f.submodule +
        " code=" + std::to_string(f.error_code) + " [" + f.level + "] " + f.info;
    }

    // Dharma driver contract v1: one status <ns>/driver with these keys first
    DiagStatus st;
    st.name = diag_name_;
    st.level = static_cast<uint8_t>(driver_level(connected, control_held, !faults.empty()));
    st.message = driver_message(connected, control_held, faults.size());
    add_kv(st, "connected", connected ? "true" : "false");
    add_kv(st, "control", control_held ? "held" : "not held");
    add_kv(st, "mode", mode);
    add_kv(st, "faults", fault_text);
    add_kv(st, "model", model);
    add_kv(st, "firmware", firmware);
    if (!sdk_ready()) {
      std::lock_guard<std::mutex> lk(slot_->mtx);
      if (!slot_->error.empty()) {
        add_kv(st, "sdk_error", slot_->error);
        st.message = "SDK: " + slot_->error;
        RCLCPP_ERROR_THROTTLE(
          get_logger(), *get_clock(), 30000, "zsibot SDK: %s (retrying)", slot_->error.c_str());
      }
    }
    if (pile_enabled_) {
      const bool up = pile_up();
      add_kv(st, "charge_state", charge_state_);
      add_kv(st, "pile", up ? "up" : (have_pile_state_ ? "pile or bridge lost" : "no bridge"));
      add_kv(st, "pile_charging", up && pile_state_.charging ? "true" : "false");
      add_kv(
        st, "pile_contacts", std::string(pile_state_.contact_neg ? "-" : "") +
        (pile_state_.contact_pos ? "+" : ""));
      add_kv(
        st, "pile_dog_state",
        pile_state_.dog_state ? l1w_pile_bridge::to_string(*pile_state_.dog_state) : "");
    }
    if (connected) {
      fill_diagnostics(st);
      publish_battery(st);
    }

    diagnostic_msgs::msg::DiagnosticArray arr;
    arr.header.stamp = get_clock()->now();
    arr.status.push_back(st);
    diag_pub_->publish(arr);
  }

  /// Add the robot's modes, versions, speed and Wi-Fi to a diagnostic status.
  void fill_diagnostics(DiagStatus & st)
  {
    const auto ver = exec_->GetVersion();
    const auto speed = exec_->GetSpeed();
    const auto wifi_ok = exec_->GetWifiResutlf();  // sic, SDK typo

    st.hardware_id = exec_->GetSn();
    add_kv(st, "dev_name", exec_->GetDevName());
    add_kv(st, "wifi_ssid", exec_->GetWifiSsid());
    add_kv(st, "function_mode", function_mode_name(exec_->GetFunctionMode()));
    add_kv(st, "control_mode", control_mode_name(exec_->GetControlMode()));
    add_kv(st, "motion_mode", motion_mode_name(exec_->GetMotionMode()));
    add_kv(st, "motion_type", std::to_string(static_cast<int>(exec_->GetMotionType())));
    add_kv(st, "speed_level", speed_level_name(exec_->GetSpeedLevel()));
    add_kv(st, "mc_version", ver.mc_version);
    add_kv(st, "dog_task_version", ver.dog_task_version);
    add_kv(st, "temperature_c", std::to_string(exec_->GetTemperature()));
    add_kv(st, "speed_forward", std::to_string(speed.speed));
    add_kv(st, "speed_angle", std::to_string(speed.angle_speed));
    add_kv(st, "speed_shift", std::to_string(speed.shift_speed));
    add_kv(st, "head_angle", std::to_string(speed.angle));
    add_kv(st, "wifi_result_received", exec_->IsRecvWifiResult() ? "true" : "false");
    add_kv(st, "wifi_result_ok", wifi_ok.has_value() ? (*wifi_ok ? "true" : "false") : "n/a");
  }

  /// Publish battery state and append its error code to diagnostics.
  void publish_battery(DiagStatus & st)
  {
    const auto b = exec_->GetBatteryInfo();
    sensor_msgs::msg::BatteryState bs;
    bs.header.stamp = get_clock()->now();
    bs.voltage = b.volt;
    const double current = ros_battery_current(b.current, charging_sign_);
    bs.current = static_cast<float>(current);  // ROS convention: positive while charging
    bs.temperature = b.temp;
    bs.percentage = battery_fraction(b.power);  // the SDK reports 0..100
    // with the pile bridge up, the pile's charging pin; otherwise the current's sign
    bs.power_supply_status = static_cast<uint8_t>(
      pile_enabled_ && pile_up() ?
      supply_status_with_pile(pile_state_.charging, current, b.power, charging_threshold_) :
      supply_status(current, b.power, charging_threshold_));
    bs.power_supply_technology = sensor_msgs::msg::BatteryState::POWER_SUPPLY_TECHNOLOGY_UNKNOWN;
    bs.present = true;
    battery_pub_->publish(bs);
    add_kv(st, "battery_error", std::to_string(b.error));
  }

  /// Append a key/value pair to a diagnostic status.
  static void add_kv(DiagStatus & st, const std::string & key, const std::string & value)
  {
    diagnostic_msgs::msg::KeyValue kv;
    kv.key = key;
    kv.value = value;
    st.values.push_back(kv);
  }

  /// The SDK client, handed over by the connect thread.
  struct SdkSlot
  {
    std::mutex mtx;
    std::shared_ptr<zsibot::ZsibotExecutor> exec;
    std::string error;  ///< why the SDK client could not be made (retried every 5 s)
    std::atomic<bool> stop{false};
  };
  std::shared_ptr<SdkSlot> slot_{std::make_shared<SdkSlot>()};
  std::thread connect_thread_;
  std::shared_ptr<zsibot::ZsibotExecutor> exec_;
  std::atomic<bool> sdk_ready_{false};
  std::atomic<bool> link_ok_{false};
  LinkMonitor link_;
  double state_timeout_{kSdkLinkTimeout};
  bool release_to_remote_{true};
  int charging_sign_{1};
  double charging_threshold_{0.2};
  std::string diag_name_;

  std::string odom_frame_;
  std::string base_frame_;
  std::string imu_frame_;
  bool publish_tf_{false};
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  StickMap sticks_;
  double cmd_timeout_{0.5};
  bool auto_control_right_{true};
  double control_retry_s_{1.0};
  bool control_requested_{false};
  bool control_confirmed_{false};
  Clock::time_point last_right_req_{};
  std::vector<std::string> joint_names_;

  std::mutex cmd_mtx_;
  geometry_msgs::msg::Twist last_cmd_;
  Clock::time_point last_cmd_time_{};
  bool have_cmd_{false};

  rclcpp::CallbackGroup::SharedPtr main_group_;
  rclcpp::CallbackGroup::SharedPtr estop_group_;

  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
  rclcpp::Publisher<geometry_msgs::msg::Vector3Stamped>::SharedPtr rpy_pub_;
  rclcpp::Publisher<geometry_msgs::msg::Vector3Stamped>::SharedPtr world_vel_pub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_pub_;
  rclcpp::Publisher<std_msgs::msg::Float32MultiArray>::SharedPtr motor_temp_pub_;
  rclcpp::Publisher<sensor_msgs::msg::BatteryState>::SharedPtr battery_pub_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diag_pub_;

  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub_;
  std::vector<rclcpp::Service<Trigger>::SharedPtr> command_srvs_;
  rclcpp::Service<SetWifi>::SharedPtr set_wifi_srv_;

  // charging pile bridge (charge_pile_bridge); used from the main callback group only
  bool pile_enabled_{false};
  std::string pile_ip_;
  int64_t pile_command_port_{8090};
  int64_t pile_state_port_{8091};
  double pile_timeout_{2.0};
  double lie_down_timeout_{10.0};
  double dock_timeout_{60.0};
  double undock_settle_{3.0};
  double undock_timeout_{15.0};
  int pile_sock_{-1};
  sockaddr_in pile_addr_{};
  l1w_pile_bridge::PileState pile_state_;
  bool have_pile_state_{false};
  double pile_state_s_{0.0};
  std::optional<l1w_pile_bridge::DogState> dog_state_;
  double dog_state_sent_s_{0.0};
  uint32_t pile_cmd_id_{0};
  bool lie_down_pending_{false};
  double lie_down_since_s_{0.0};
  ChargeTracker tracker_;
  std::string charge_state_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr charge_state_pub_;
  std::vector<rclcpp::Service<Trigger>::SharedPtr> pile_srvs_;
  rclcpp::TimerBase::SharedPtr pile_timer_;

  rclcpp::TimerBase::SharedPtr control_timer_;
  rclcpp::TimerBase::SharedPtr fast_timer_;
  rclcpp::TimerBase::SharedPtr slow_timer_;
};
}  // namespace l1w_driver

/// Spin the driver on a 2-thread executor so emergency_stop is never blocked.
int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<l1w_driver::L1wDriverNode>();
  rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 2);
  executor.add_node(node);
  executor.spin();  // until SIGINT / SIGTERM
  executor.remove_node(node);
  node.reset();  // zero command and close the SDK while logging still works
  rclcpp::shutdown();
  return 0;
}
