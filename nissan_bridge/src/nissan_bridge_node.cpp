// Receives flattened LabVIEW UDP clusters and publishes their ROS 2 messages.
// Sends the control command cluster (ID 5) back to the cRIO at a fixed rate.

#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <unistd.h>

#include <array>
#include <atomic>
#include <chrono>
#include <cerrno>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <iomanip>
#include <limits>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "geometry_msgs/msg/twist.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "nissan_bridge_msgs/msg/ev_battery_history.hpp"
#include "nissan_bridge_msgs/msg/ev_battery_power.hpp"
#include "nissan_bridge_msgs/msg/ev_thermal.hpp"
#include "nissan_bridge_msgs/msg/float64_stamped.hpp"
#include "nissan_bridge_msgs/msg/vehicle_state.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/temperature.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/float64.hpp"
#include "std_msgs/msg/int32.hpp"

namespace
{
constexpr std::size_t kValueBytes = sizeof(float);
constexpr std::array<std::size_t, 4> kClusterValueCounts{8, 24, 16, 13};
// Cluster 4 before Measurement_Marker was added: still accepted, with a warning
constexpr std::size_t kLegacyCluster4ValueCount = 12;
constexpr int64_t kNanosecondsPerSecond = 1000000000LL;
constexpr double kSecondsPerHour = 3600.0;
// Longer gaps between cluster 1 packets are not integrated into battery/energy_consumed
constexpr double kMaxEnergyIntegrationGapSec = 1.0;

// Outgoing control cluster: ID, Timestamp, vehicle_speed_ref_cmd, vehicle_steering_cmd,
// accel_cmd, brake_cmd, control_state_cmd, buzzer, green_brake_light
constexpr float kControlClusterId = 5.0F;
constexpr std::size_t kControlClusterValueCount = 9;
constexpr int kControlStateMin = 1;   // [1] Manual
constexpr int kControlStateMax = 5;   // [5] Testing
constexpr int kGreenBrakeLightMin = 0;   // [0] Off
constexpr int kGreenBrakeLightMax = 3;   // [1] On, [2] Slow blinking, [3] Fast blinking

float bytesToFloat(const uint8_t * bytes, bool big_endian_source)
{
  uint32_t raw;
  std::memcpy(&raw, bytes, sizeof(raw));
  if (big_endian_source) {
    raw = __builtin_bswap32(raw);
  }
  float value;
  std::memcpy(&value, &raw, sizeof(value));
  return value;
}

void floatToBytes(float value, uint8_t * bytes, bool big_endian_target)
{
  uint32_t raw;
  std::memcpy(&raw, &value, sizeof(raw));
  if (big_endian_target) {
    raw = __builtin_bswap32(raw);
  }
  std::memcpy(bytes, &raw, sizeof(raw));
}

bool toByte(float value, uint8_t & result)
{
  if (!std::isfinite(value) || value < 0.0F || value > 255.0F || std::floor(value) != value) {
    return false;
  }
  result = static_cast<uint8_t>(value);
  return true;
}

constexpr double kSecondsPerTick = 1e-7;   // 100 ns
// The cRIO CAN time stamps are a U32 count of 100 ns ticks: they wrap every ~429.5 s
constexpr double kTickWrap = 4294967296.0;   // 2^32 ticks
constexpr double kHalfTickWrap = kTickWrap / 2.0;

// Turns one wrapping CAN tick field into seconds that keep increasing across wraps.
// A drop of more than half the range is a wrap (or a cRIO counter reset); a jump of more
// than half the range forward right after a wrap is a late pre-wrap sample.
class TickUnwrapper
{
public:
  double toSec(float ticks)
  {
    const double raw = static_cast<double>(ticks);
    if (!std::isfinite(raw) || raw < 0.0) {
      return raw * kSecondsPerTick;
    }
    double wraps = static_cast<double>(wrap_count_);
    if (!has_last_) {
      has_last_ = true;
      last_raw_ = raw;
    } else if (raw < last_raw_ - kHalfTickWrap) {
      ++wrap_count_;
      wraps += 1.0;
      last_raw_ = raw;
    } else if (raw > last_raw_ + kHalfTickWrap && wrap_count_ > 0) {
      wraps -= 1.0;   // reordered packet from before the last wrap: state unchanged
    } else {
      last_raw_ = raw;
    }
    return (wraps * kTickWrap + raw) * kSecondsPerTick;
  }

private:
  bool has_last_{false};
  double last_raw_{0.0};
  uint64_t wrap_count_{0};
};

// One unwrapper per CAN tick field of the incoming clusters
enum TickField : std::size_t
{
  kEv1db, kEv1dc,                                                     // cluster 1
  kEv54a, kEv54c, kEv54f, kEv55a, kEv55b, kEv5bc, kCar510, kCar5b3,   // cluster 2
  kEv59e, kEv5c0,                                                     // cluster 3
  kCar284, kCar002, kCar358,                                          // cluster 4
  kTickFieldCount
};
}  // namespace

class NissanBridgeNode : public rclcpp::Node
{
public:
  NissanBridgeNode()
  : Node("nissan_bridge_node")
  {
    listen_port_ = declare_parameter<int>("listen_port", 63334);
    source_ip_ = declare_parameter<std::string>("source_ip", "192.162.11.22");
    big_endian_source_ = declare_parameter<bool>("big_endian_source", true);
    time_diff_threshold_sec_ = declare_parameter<double>("time_diff_threshold_sec", 0.5);
    debug_ = declare_parameter<bool>("debug", false);
    // Sign applied to LB_Current for p_mech/energy_consumed only (+ = discharge)
    battery_current_sign_ = declare_parameter<double>("battery_current_sign", -1.0);
    // "pack" = CAR 0x5B3 BatteryPackTemperature, "hist_avg" = EV 0x5C0 HistData_Temperature_AVG
    battery_temperature_source_ = declare_parameter<std::string>(
      "battery_temperature_source", "pack");
    if (battery_temperature_source_ != "pack" && battery_temperature_source_ != "hist_avg") {
      throw std::runtime_error(
              "battery_temperature_source must be \"pack\" or \"hist_avg\", got \"" +
              battery_temperature_source_ + "\"");
    }
    frame_id_ = declare_parameter<std::string>("frame_id", "base_link");
    const bool send_control = declare_parameter<bool>("send_control", true);
    crio_ip_ = declare_parameter<std::string>("crio_ip", source_ip_);
    crio_cmd_port_ = declare_parameter<int>("crio_cmd_port", 63333);
    const double control_rate_hz = declare_parameter<double>("control_rate_hz", 100.0);
    // Only a warning: the last received command values are still sent
    cmd_timeout_sec_ = declare_parameter<double>("cmd_timeout_sec", 0.5);
    wheelbase_ = declare_parameter<double>("wheelbase", 2.7);
    steering_ratio_ = declare_parameter<double>("steering_ratio", 1.0);
    if (!(wheelbase_ > 0.0) || !(steering_ratio_ > 0.0)) {
      throw std::runtime_error("wheelbase and steering_ratio must be positive");
    }
    if (!(control_rate_hz > 0.0)) {
      throw std::runtime_error("control_rate_hz must be positive");
    }

    battery_power_publisher_ = create_publisher<nissan_bridge_msgs::msg::EvBatteryPower>(
      "ev/battery_power", 10);
    thermal_publisher_ = create_publisher<nissan_bridge_msgs::msg::EvThermal>("ev/thermal", 10);
    battery_history_publisher_ = create_publisher<nissan_bridge_msgs::msg::EvBatteryHistory>(
      "ev/battery_history", 10);
    vehicle_state_publisher_ = create_publisher<nissan_bridge_msgs::msg::VehicleState>(
      "vehicle/state", 10);

    soc_publisher_ = create_publisher<Float64Stamped>("battery/soc", 10);
    voltage_publisher_ = create_publisher<Float64Stamped>("battery/voltage", 10);
    current_publisher_ = create_publisher<Float64Stamped>("battery/current", 10);
    battery_temperature_publisher_ = create_publisher<sensor_msgs::msg::Temperature>(
      "battery/temperature", 10);
    soh_publisher_ = create_publisher<Float64Stamped>("battery/soh", 10);
    energy_consumed_publisher_ = create_publisher<Float64Stamped>("battery/energy_consumed", 10);
    max_load_power_publisher_ = create_publisher<Float64Stamped>("battery/max_load_power", 10);
    max_charge_power_publisher_ = create_publisher<Float64Stamped>(
      "battery/max_charge_power", 10);
    p_mech_publisher_ = create_publisher<Float64Stamped>("ev/powertrain/p_mech", 10);
    vehicle_status_publisher_ = create_publisher<geometry_msgs::msg::TwistStamped>(
      "vehicle_status", 10);
    vehicle_steering_tire_angle_publisher_ = create_publisher<std_msgs::msg::Float64>(
      "vehicle_steering_tire_angle", 10);
    vehicle_speed_kmph_publisher_ = create_publisher<std_msgs::msg::Float64>(
      "vehicle_speed_kmph", 10);
    ambient_temperature_publisher_ = create_publisher<sensor_msgs::msg::Temperature>(
      "vehicle/ambient_temperature", 10);

    cmd_vel_subscription_ = create_subscription<geometry_msgs::msg::Twist>(
      "cmd_vel", 10, [this](const geometry_msgs::msg::Twist::SharedPtr msg) {
        speed_ref_cmd_ = static_cast<float>(msg->linear.x);
        steering_cmd_ = static_cast<float>(msg->angular.z);
        last_cmd_vel_time_ = std::chrono::steady_clock::now();
      });
    accel_cmd_subscription_ = create_subscription<Float64Stamped>(
      "control/accel_cmd", 10, [this](const Float64Stamped::SharedPtr msg) {
        accel_cmd_ = static_cast<float>(msg->data);
      });
    brake_cmd_subscription_ = create_subscription<Float64Stamped>(
      "control/brake_cmd", 10, [this](const Float64Stamped::SharedPtr msg) {
        brake_cmd_ = static_cast<float>(msg->data);
      });
    control_state_cmd_subscription_ = create_subscription<std_msgs::msg::Int32>(
      "control/control_state_cmd", 10, [this](const std_msgs::msg::Int32::SharedPtr msg) {
        if (msg->data < kControlStateMin || msg->data > kControlStateMax) {
          RCLCPP_WARN(
            get_logger(), "Ignoring control_state_cmd %d (expected %d-%d)",
            msg->data, kControlStateMin, kControlStateMax);
          return;
        }
        control_state_cmd_ = static_cast<float>(msg->data);
      });
    buzzer_cmd_subscription_ = create_subscription<std_msgs::msg::Bool>(
      "control/buzzer_cmd", 10, [this](const std_msgs::msg::Bool::SharedPtr msg) {
        buzzer_cmd_ = msg->data ? 1.0F : 0.0F;
      });
    green_brake_light_cmd_subscription_ = create_subscription<std_msgs::msg::Int32>(
      "control/green_brake_light_cmd", 10, [this](const std_msgs::msg::Int32::SharedPtr msg) {
        if (msg->data < kGreenBrakeLightMin || msg->data > kGreenBrakeLightMax) {
          RCLCPP_WARN(
            get_logger(), "Ignoring green_brake_light_cmd %d (expected %d-%d)",
            msg->data, kGreenBrakeLightMin, kGreenBrakeLightMax);
          return;
        }
        green_brake_light_cmd_ = static_cast<float>(msg->data);
      });

    start_time_ = std::chrono::steady_clock::now();
    if (send_control) {
      setupControlSender(control_rate_hz);
    } else {
      RCLCPP_INFO(get_logger(), "Control cluster (ID 5) sending disabled (send_control:=false)");
    }

    socket_fd_ = socket(AF_INET, SOCK_DGRAM, 0);
    if (socket_fd_ < 0) {
      throw std::runtime_error(
              std::string("Failed to create UDP socket: ") + std::strerror(errno));
    }

    int reuse = 1;
    setsockopt(socket_fd_, SOL_SOCKET, SO_REUSEADDR, &reuse, sizeof(reuse));

    timeval timeout{};
    timeout.tv_sec = 1;
    setsockopt(socket_fd_, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout));

    sockaddr_in address{};
    address.sin_family = AF_INET;
    address.sin_addr.s_addr = INADDR_ANY;
    address.sin_port = htons(static_cast<uint16_t>(listen_port_));

    if (bind(socket_fd_, reinterpret_cast<sockaddr *>(&address), sizeof(address)) < 0) {
      const std::string error = std::strerror(errno);
      close(socket_fd_);
      socket_fd_ = -1;
      throw std::runtime_error(
              "Failed to bind UDP socket on port " + std::to_string(listen_port_) + ": " + error);
    }

    RCLCPP_INFO(
      get_logger(), "Listening on 0.0.0.0:%d for LabVIEW UDP packets from %s",
      listen_port_, source_ip_.c_str());

    running_ = true;
    receive_thread_ = std::thread(&NissanBridgeNode::receiveLoop, this);
  }

  ~NissanBridgeNode() override
  {
    running_ = false;
    if (receive_thread_.joinable()) {
      receive_thread_.join();
    }
    if (socket_fd_ >= 0) {
      close(socket_fd_);
    }
    if (send_socket_fd_ >= 0) {
      close(send_socket_fd_);
    }
  }

private:
  using Float64Stamped = nissan_bridge_msgs::msg::Float64Stamped;

  void receiveLoop()
  {
    std::array<uint8_t, 65536> buffer{};

    while (running_ && rclcpp::ok()) {
      sockaddr_in sender_address{};
      socklen_t sender_length = sizeof(sender_address);
      const ssize_t received = recvfrom(
        socket_fd_, buffer.data(), buffer.size(), 0,
        reinterpret_cast<sockaddr *>(&sender_address), &sender_length);

      if (received < 0) {
        if (errno == EWOULDBLOCK || errno == EAGAIN) {
          continue;
        }
        RCLCPP_ERROR(get_logger(), "recvfrom() failed: %s", std::strerror(errno));
        continue;
      }

      char sender_ip[INET_ADDRSTRLEN]{};
      inet_ntop(AF_INET, &sender_address.sin_addr, sender_ip, sizeof(sender_ip));
      const uint16_t sender_port = ntohs(sender_address.sin_port);
      if (source_ip_ != sender_ip) {
        RCLCPP_WARN(
          get_logger(), "Ignoring UDP packet from unexpected source %s:%u (expected %s)",
          sender_ip, sender_port, source_ip_.c_str());
        continue;
      }

      if (static_cast<std::size_t>(received) < kValueBytes ||
        static_cast<std::size_t>(received) % kValueBytes != 0)
      {
        RCLCPP_WARN(
          get_logger(), "Ignoring malformed UDP packet from %s:%u (%zd bytes)",
          sender_ip, sender_port, received);
        continue;
      }

      const std::size_t value_count = static_cast<std::size_t>(received) / kValueBytes;
      std::vector<float> values(value_count);
      for (std::size_t index = 0; index < value_count; ++index) {
        values[index] = bytesToFloat(buffer.data() + index * kValueBytes, big_endian_source_);
      }

      const float cluster_id = values[0];
      if (!std::isfinite(cluster_id) || std::floor(cluster_id) != cluster_id ||
        cluster_id < 1.0F || cluster_id > 4.0F)
      {
        RCLCPP_WARN(get_logger(), "Ignoring packet with invalid cluster ID %.3f", cluster_id);
        continue;
      }

      const std::size_t expected_count = kClusterValueCounts[static_cast<std::size_t>(cluster_id) - 1];
      const bool legacy_cluster4 = cluster_id == 4.0F && value_count == kLegacyCluster4ValueCount;
      if (legacy_cluster4) {
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 5000,
          "Cluster 4 packet with %zu floats (no Measurement_Marker); expected %zu, "
          "publishing measurement_marker=0", value_count, expected_count);
      } else if (value_count != expected_count) {
        RCLCPP_WARN(
          get_logger(), "Ignoring cluster %.0f packet with %zu floats; expected %zu",
          cluster_id, value_count, expected_count);
        continue;
      }

      // Only cluster 4 values[1] (RT_Time, seconds) is a reliable time source; the CAN tick
      // fields of the other clusters are not checked against ROS time
      const bool has_rt_time = cluster_id == 4.0F;
      const double time_diff_sec = has_rt_time ?
        checkTimeDifference(values[1]) : std::numeric_limits<double>::quiet_NaN();
      if (debug_) {
        std::ostringstream packet_log;
        packet_log << std::fixed << std::setprecision(6)
                   << "Cluster " << cluster_id << " (" << received << " bytes)";
        if (has_rt_time) {
          packet_log << ", time diff=" << time_diff_sec << " sec";
        }
        packet_log << ":";
        for (std::size_t index = 0; index < values.size(); ++index) {
          packet_log << " [" << index << "]=" << values[index];
        }
        RCLCPP_INFO(get_logger(), "%s", packet_log.str().c_str());
      }

      switch (static_cast<unsigned int>(cluster_id)) {
        case 1:
          publishBatteryPower(values);
          break;
        case 2:
          publishThermal(values);
          break;
        case 3:
          publishBatteryHistory(values);
          break;
        case 4:
          publishVehicleState(values);
          break;
        default:
          break;
      }
    }
  }

  void setupControlSender(double rate_hz)
  {
    send_socket_fd_ = socket(AF_INET, SOCK_DGRAM, 0);
    if (send_socket_fd_ < 0) {
      throw std::runtime_error(
              std::string("Failed to create UDP send socket: ") + std::strerror(errno));
    }
    crio_address_.sin_family = AF_INET;
    crio_address_.sin_port = htons(static_cast<uint16_t>(crio_cmd_port_));
    if (inet_pton(AF_INET, crio_ip_.c_str(), &crio_address_.sin_addr) != 1) {
      close(send_socket_fd_);
      send_socket_fd_ = -1;
      throw std::runtime_error("Invalid crio_ip \"" + crio_ip_ + "\"");
    }
    control_timer_ = create_wall_timer(
      std::chrono::duration<double>(1.0 / rate_hz),
      std::bind(&NissanBridgeNode::sendControlCluster, this));
    RCLCPP_INFO(
      get_logger(), "Sending control cluster (ID 5) to %s:%d at %.1f Hz",
      crio_ip_.c_str(), crio_cmd_port_, rate_hz);
  }

  void sendControlCluster()
  {
    const auto steady_now = std::chrono::steady_clock::now();
    // Seconds since node start (float precision stays below 10 ms for ~1 day of uptime)
    const float timestamp = std::chrono::duration<float>(steady_now - start_time_).count();

    const bool cmd_vel_stale = !last_cmd_vel_time_ ||
      std::chrono::duration<double>(steady_now - *last_cmd_vel_time_).count() > cmd_timeout_sec_;
    if (cmd_vel_stale && control_state_cmd_ != static_cast<float>(kControlStateMin)) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 1000,
        "cmd_vel not received for more than %.3f sec while control_state_cmd is %.0f",
        cmd_timeout_sec_, control_state_cmd_);
    }

    const std::array<float, kControlClusterValueCount> values{
      kControlClusterId, timestamp, speed_ref_cmd_, steering_cmd_,
      accel_cmd_, brake_cmd_, control_state_cmd_, buzzer_cmd_,
      green_brake_light_cmd_};
    std::array<uint8_t, kControlClusterValueCount * kValueBytes> buffer{};
    for (std::size_t index = 0; index < values.size(); ++index) {
      floatToBytes(values[index], buffer.data() + index * kValueBytes, big_endian_source_);
    }

    const ssize_t sent = sendto(
      send_socket_fd_, buffer.data(), buffer.size(), 0,
      reinterpret_cast<const sockaddr *>(&crio_address_), sizeof(crio_address_));
    if (sent < 0) {
      RCLCPP_ERROR_THROTTLE(
        get_logger(), *get_clock(), 1000, "sendto() failed: %s", std::strerror(errno));
    }
  }

  double checkTimeDifference(float rt_time_sec)
  {
    if (!std::isfinite(rt_time_sec) || rt_time_sec < 0.0F) {
      RCLCPP_WARN(get_logger(), "Ignoring invalid RT_Time %.3f", rt_time_sec);
      return std::numeric_limits<double>::quiet_NaN();
    }

    const int64_t ros_time_ns = now().nanoseconds();
    const int64_t rt_time_ns = std::llround(
      static_cast<double>(rt_time_sec) * static_cast<double>(kNanosecondsPerSecond));

    if (!time_baseline_set_ || rt_time_ns < first_rt_time_ns_) {
      time_baseline_set_ = true;
      first_rt_time_ns_ = rt_time_ns;
      first_ros_time_ns_ = ros_time_ns;
      RCLCPP_INFO(
        get_logger(),
        "Initial ROS/cRIO RT time diff: 0.000000 sec (baseline established)");
      return 0.0;
    }

    const int64_t ros_elapsed_ns = ros_time_ns - first_ros_time_ns_;
    const int64_t rt_elapsed_ns = rt_time_ns - first_rt_time_ns_;
    const double diff_sec = static_cast<double>(ros_elapsed_ns - rt_elapsed_ns) /
      static_cast<double>(kNanosecondsPerSecond);

    if (std::fabs(diff_sec) > time_diff_threshold_sec_) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 1000,
        "ROS/RT_Time elapsed-time difference is %.6f sec (threshold %.3f sec)",
        diff_sec, time_diff_threshold_sec_);
    }
    return diff_sec;
  }

  void publishBatteryPower(const std::vector<float> & values)
  {
    nissan_bridge_msgs::msg::EvBatteryPower message;
    message.header.stamp = now();
    message.header.frame_id = frame_id_;
    message.ev_1db_timestamp = ticksToSec(kEv1db, values[1]);
    message.ev_1db_lb_voltage = values[2];
    message.ev_1db_lb_current = values[3];
    message.ev_1db_lb_usable_soc = values[4];
    message.ev_1dc_timestamp = ticksToSec(kEv1dc, values[5]);
    message.ev_1dc_lb_charge_power_limit = values[6];
    message.ev_1dc_lb_discharge_power_limit = values[7];
    battery_power_publisher_->publish(message);

    publishFloat(voltage_publisher_, message.header.stamp, values[2]);
    publishFloat(current_publisher_, message.header.stamp, values[3]);
    publishFloat(max_charge_power_publisher_, message.header.stamp, values[6]);
    publishFloat(max_load_power_publisher_, message.header.stamp, values[7]);

    const double power = values[2] * battery_current_sign_ * values[3];   // W, + = discharge
    // No motor power signal in the UDP clusters: battery terminal power is used instead
    publishFloat(p_mech_publisher_, message.header.stamp, power);

    const auto steady_now = std::chrono::steady_clock::now();
    if (std::isfinite(power)) {
      if (energy_integration_started_) {
        const double dt_sec = std::chrono::duration<double>(steady_now - last_power_time_).count();
        if (dt_sec <= kMaxEnergyIntegrationGapSec) {
          energy_consumed_wh_ += 0.5 * (power + last_power_w_) * dt_sec / kSecondsPerHour;
        }
      }
      energy_integration_started_ = true;
      last_power_w_ = power;
      last_power_time_ = steady_now;
    }
    publishFloat(energy_consumed_publisher_, message.header.stamp, energy_consumed_wh_);
  }

  void publishThermal(const std::vector<float> & values)
  {
    nissan_bridge_msgs::msg::EvThermal message;
    message.header.stamp = now();
    message.header.frame_id = frame_id_;
    message.ev_54a_timestamp = ticksToSec(kEv54a, values[1]);
    message.ev_54a_ambient_temp_ac = values[2];
    message.ev_54c_timestamp = ticksToSec(kEv54c, values[3]);
    message.ev_54c_ac_evaporator_temperature = values[4];
    message.ev_54f_timestamp = ticksToSec(kEv54f, values[5]);
    message.ev_54f_interior_intake_temp = values[6];
    message.ev_55a_timestamp = ticksToSec(kEv55a, values[7]);
    message.ev_55a_motor_temperature = values[8];
    message.ev_55a_igbt_temperature = values[9];
    message.ev_55a_igbt_driver_board_temperature = values[10];
    message.ev_55a_inverter_com_board_temp = values[11];
    message.ev_55b_timestamp = ticksToSec(kEv55b, values[12]);
    message.ev_55b_lb_soc = values[13];
    message.ev_5bc_timestamp = ticksToSec(kEv5bc, values[14]);
    message.ev_5bc_lb_capacity_deterioration_rate = values[15];
    message.ev_5bc_lb_remain_capacity_gids = values[16];
    message.ev_5bc_lb_temperature_segment_for_dash = values[17];
    message.car_510_timestamp = ticksToSec(kCar510, values[18]);
    message.car_510_outside_ambient_temperature = values[19];
    message.car_5b3_timestamp = ticksToSec(kCar5b3, values[20]);
    message.car_5b3_battery_state_of_health = values[21];
    message.car_5b3_battery_gids = values[22];
    message.car_5b3_battery_pack_temperature = values[23];
    thermal_publisher_->publish(message);

    publishFloat(soc_publisher_, message.header.stamp, values[13]);
    publishFloat(soh_publisher_, message.header.stamp, values[21]);
    publishTemperature(ambient_temperature_publisher_, message.header.stamp, values[19]);
    if (battery_temperature_source_ == "pack") {
      publishTemperature(battery_temperature_publisher_, message.header.stamp, values[23]);
    }
  }

  void publishBatteryHistory(const std::vector<float> & values)
  {
    nissan_bridge_msgs::msg::EvBatteryHistory message;
    message.header.stamp = now();
    message.header.frame_id = frame_id_;
    message.ev_59e_timestamp = ticksToSec(kEv59e, values[1]);
    message.ev_59e_lb_full_capacity_for_qc = values[2];
    message.ev_5c0_timestamp = ticksToSec(kEv5c0, values[3]);
    message.ev_5c0_degr_int_res_coeff_min = values[4];
    message.ev_5c0_degr_int_res_coeff_max = values[5];
    message.ev_5c0_degr_int_res_coeff_avg = values[6];
    message.ev_5c0_cell_voltage_min = values[7];
    message.ev_5c0_cell_voltage_max = values[8];
    message.ev_5c0_cell_voltage_avg = values[9];
    message.ev_5c0_temperature_min = values[10];
    message.ev_5c0_temperature_max = values[11];
    message.ev_5c0_temperature_avg = values[12];
    message.ev_5c0_temp_wakeup_phase_min = values[13];
    message.ev_5c0_temp_wakeup_phase_max = values[14];
    message.ev_5c0_temp_wakeup_phase_avg = values[15];
    battery_history_publisher_->publish(message);

    if (battery_temperature_source_ == "hist_avg") {
      publishTemperature(battery_temperature_publisher_, message.header.stamp, values[12]);
    }
  }

  void publishVehicleState(const std::vector<float> & values)
  {
    nissan_bridge_msgs::msg::VehicleState message;
    message.header.stamp = now();
    message.header.frame_id = frame_id_;
    message.rt_time = values[1];    // not CAN ticks
    message.aut_time = values[2];   // not CAN ticks
    message.car_284_timestamp = ticksToSec(kCar284, values[3]);
    message.car_284_vehicle_speed_from_abs = values[4];
    message.car_002_timestamp = ticksToSec(kCar002, values[5]);
    message.car_002_steering_angle = values[6];
    message.accel_pedal_state = values[7];
    message.brake_pedal_state = values[8];
    if (!toByte(values[9], message.control_state) ||
      !toByte(values[11], message.car_358_turn_signal_status))
    {
      RCLCPP_WARN(get_logger(), "Ignoring vehicle state packet with invalid byte field");
      return;
    }
    message.measurement_marker = 0;
    if (values.size() > 12 && !toByte(values[12], message.measurement_marker)) {
      message.measurement_marker = 0;
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "Invalid Measurement_Marker %.3f in cluster 4, publishing measurement_marker=0",
        values[12]);
    }
    message.car_358_timestamp = ticksToSec(kCar358, values[10]);
    vehicle_state_publisher_->publish(message);

    vehicle_speed_mps_ = values[4];
    steering_wheel_angle_ = values[6];  // rad, steering wheel

    // Kinematic bicycle model: yaw rate from speed and road wheel angle
    const double delta = steering_wheel_angle_ / steering_ratio_;
    geometry_msgs::msg::TwistStamped status;
    status.header.stamp = message.header.stamp;
    status.header.frame_id = frame_id_;
    status.twist.linear.x = vehicle_speed_mps_;
    status.twist.angular.z = vehicle_speed_mps_ * std::tan(delta) / wheelbase_;
    vehicle_status_publisher_->publish(status);

    std_msgs::msg::Float64 tire_angle;
    tire_angle.data = delta;
    vehicle_steering_tire_angle_publisher_->publish(tire_angle);

    std_msgs::msg::Float64 speed_kmph;
    speed_kmph.data = vehicle_speed_mps_ * 3.6;
    vehicle_speed_kmph_publisher_->publish(speed_kmph);
  }

  double ticksToSec(TickField field, float ticks)
  {
    return tick_unwrappers_[field].toSec(ticks);
  }

  void publishFloat(
    const rclcpp::Publisher<Float64Stamped>::SharedPtr & publisher,
    const builtin_interfaces::msg::Time & stamp, double value)
  {
    Float64Stamped message;
    message.header.stamp = stamp;
    message.header.frame_id = frame_id_;
    message.data = value;
    publisher->publish(message);
  }

  void publishTemperature(
    const rclcpp::Publisher<sensor_msgs::msg::Temperature>::SharedPtr & publisher,
    const builtin_interfaces::msg::Time & stamp, double celsius)
  {
    sensor_msgs::msg::Temperature message;
    message.header.stamp = stamp;
    message.header.frame_id = frame_id_;
    message.temperature = celsius;
    publisher->publish(message);
  }

  int listen_port_{63334};
  std::string source_ip_{"192.162.11.22"};
  bool big_endian_source_{true};
  double time_diff_threshold_sec_{0.5};
  bool debug_{false};
  double battery_current_sign_{-1.0};
  std::string battery_temperature_source_{"pack"};
  std::string frame_id_{"base_link"};
  std::string crio_ip_;
  int crio_cmd_port_{63333};
  double cmd_timeout_sec_{0.5};
  double wheelbase_{2.7};
  double steering_ratio_{1.0};
  double steering_wheel_angle_{0.0};
  double vehicle_speed_mps_{0.0};
  int send_socket_fd_{-1};
  sockaddr_in crio_address_{};
  std::chrono::steady_clock::time_point start_time_;
  std::optional<std::chrono::steady_clock::time_point> last_cmd_vel_time_;
  float speed_ref_cmd_{0.0F};
  float steering_cmd_{0.0F};
  float accel_cmd_{0.0F};
  float brake_cmd_{0.0F};
  float control_state_cmd_{static_cast<float>(kControlStateMin)};
  float buzzer_cmd_{0.0F};
  float green_brake_light_cmd_{0.0F};
  rclcpp::TimerBase::SharedPtr control_timer_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_subscription_;
  rclcpp::Subscription<Float64Stamped>::SharedPtr accel_cmd_subscription_;
  rclcpp::Subscription<Float64Stamped>::SharedPtr brake_cmd_subscription_;
  rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr control_state_cmd_subscription_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr buzzer_cmd_subscription_;
  rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr green_brake_light_cmd_subscription_;
  bool energy_integration_started_{false};
  double energy_consumed_wh_{0.0};
  double last_power_w_{0.0};
  std::chrono::steady_clock::time_point last_power_time_;
  int socket_fd_{-1};
  std::atomic<bool> running_{false};
  std::thread receive_thread_;
  std::array<TickUnwrapper, kTickFieldCount> tick_unwrappers_{};
  bool time_baseline_set_{false};
  int64_t first_rt_time_ns_{0};
  int64_t first_ros_time_ns_{0};
  rclcpp::Publisher<nissan_bridge_msgs::msg::EvBatteryPower>::SharedPtr battery_power_publisher_;
  rclcpp::Publisher<nissan_bridge_msgs::msg::EvThermal>::SharedPtr thermal_publisher_;
  rclcpp::Publisher<nissan_bridge_msgs::msg::EvBatteryHistory>::SharedPtr
    battery_history_publisher_;
  rclcpp::Publisher<nissan_bridge_msgs::msg::VehicleState>::SharedPtr vehicle_state_publisher_;
  rclcpp::Publisher<Float64Stamped>::SharedPtr soc_publisher_;
  rclcpp::Publisher<Float64Stamped>::SharedPtr voltage_publisher_;
  rclcpp::Publisher<Float64Stamped>::SharedPtr current_publisher_;
  rclcpp::Publisher<sensor_msgs::msg::Temperature>::SharedPtr battery_temperature_publisher_;
  rclcpp::Publisher<Float64Stamped>::SharedPtr soh_publisher_;
  rclcpp::Publisher<Float64Stamped>::SharedPtr energy_consumed_publisher_;
  rclcpp::Publisher<Float64Stamped>::SharedPtr max_load_power_publisher_;
  rclcpp::Publisher<Float64Stamped>::SharedPtr max_charge_power_publisher_;
  rclcpp::Publisher<Float64Stamped>::SharedPtr p_mech_publisher_;
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr vehicle_status_publisher_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr vehicle_steering_tire_angle_publisher_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr vehicle_speed_kmph_publisher_;
  rclcpp::Publisher<sensor_msgs::msg::Temperature>::SharedPtr ambient_temperature_publisher_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    auto node = std::make_shared<NissanBridgeNode>();
    rclcpp::spin(node);
  } catch (const std::exception & error) {
    RCLCPP_FATAL(rclcpp::get_logger("nissan_bridge_node"), "Fatal error: %s", error.what());
  }
  rclcpp::shutdown();
  return 0;
}