// MoshBSystem: the ros2_control hardware component for MoSH-B's two drive wheels.
#ifndef MOSH_B_HARDWARE__MOSH_B_SYSTEM_HPP_
#define MOSH_B_HARDWARE__MOSH_B_SYSTEM_HPP_

#include <array>
#include <chrono>
#include <optional>
#include <string>
#include <vector>

#include "hardware_interface/system_interface.hpp"
#include "mosh_b_hardware/mbp_protocol.hpp"
#include "mosh_b_hardware/ros2_control_compat.hpp"
#include "mosh_b_hardware/serial_port.hpp"
#include "rclcpp_lifecycle/state.hpp"

namespace mosh_b_hardware
{

class MoshBSystem : public hardware_interface::SystemInterface
{
public:
  using CallbackReturn = hardware_interface::CallbackReturn;

#if MOSH_B_PARAMS_INIT
  CallbackReturn on_init(const hardware_interface::HardwareComponentInterfaceParams & params) override;
#else
  CallbackReturn on_init(const hardware_interface::HardwareInfo & info) override;
#endif
#if !MOSH_B_HANDLE_API
  // Classic interface export (ros2_control before the handle API): ros2_control reads/writes the doubles below.
#  pragma GCC diagnostic push
#  pragma GCC diagnostic ignored "-Wdeprecated-declarations"
  std::vector<hardware_interface::StateInterface> export_state_interfaces() override;
  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;
#  pragma GCC diagnostic pop
#endif
  CallbackReturn on_configure(const rclcpp_lifecycle::State & previous_state) override;
  CallbackReturn on_cleanup(const rclcpp_lifecycle::State & previous_state) override;
  CallbackReturn on_activate(const rclcpp_lifecycle::State & previous_state) override;
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State & previous_state) override;
  CallbackReturn on_error(const rclcpp_lifecycle::State & previous_state) override;

  hardware_interface::return_type read(const rclcpp::Time & time, const rclcpp::Duration & period) override;
  hardware_interface::return_type write(const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  using Clock = std::chrono::steady_clock;

  struct Wheel
  {
    std::string joint;
    int cpr = 0;
    bool invert = false;
    int64_t offset = 0;           // counts added after a firmware reset, so position stays continuous
    int32_t last_enc = 0;         // raw counts in the newest valid $S
    double position = 0.0;        // rad
    double velocity = 0.0;        // rad/s
#if MOSH_B_HANDLE_API
    hardware_interface::StateInterface::SharedPtr pos_handle, vel_handle;
    hardware_interface::CommandInterface::SharedPtr cmd_handle;
#else
    double state_pos = 0.0, state_vel = 0.0, cmd = 0.0;   // exported to ros2_control
#endif
  };

  struct Params
  {
    std::string device;
    int baud = 115200;
    int pid_rate = 50;
    double max_wheel_speed = 6.0;   // rad/s, commands are clamped to it
    int stale_warn_ms = 100;        // no new $S for this long: velocity reported as 0, warning
    int stale_error_ms = 2000;
    int handshake_timeout_ms = 3000;
    std::optional<std::array<double, 6>> gains;   // kp, ki, kd, kff, kff2, min_pwm; empty = keep the Nano's
  };

  // Reads everything waiting on the port and handles each complete line.
  bool drain();
  void handle_state(const mbp::State & s);
  void handle_reset(const char * why);
  bool send(const std::string & line);
  bool wait_for(char type, int timeout_ms, mbp::Message * out = nullptr);
  void stop_wheels();
  // The only places that touch ros2_control's interfaces (one per API, see ros2_control_compat.hpp).
  void bind_interfaces();
  void publish_states(bool zero_velocity = false);
  double command(std::size_t i);
  void zero_commands();
  void log_diagnostics();

  Params p_;
  SerialPort port_;
  mbp::LineAssembler assembler_;
  std::vector<std::optional<std::string>> lines_;   // reused buffer, avoids allocating every cycle
  std::array<Wheel, 2> wheels_;                     // [0] left, [1] right
  std::vector<mbp::Message> replies_;               // $I / $A seen by drain() while someone waits for them

  // Stream state
  bool have_state_ = false;       // at least one valid $S since activate or the last reset
  mbp::State last_{};             // newest valid $S
  bool vel_pending_ = false;      // a velocity is computed between two consecutive frames
  mbp::State vel_from_{};         // the frame velocity is computed from
  bool boot_cleared_ = false;     // we have seen $S with BOOT cleared (the Nano took our commands)
  bool configured_ = false;       // the configure handshake is done; any further $I means a reset
  bool active_ = false;           // after on_activate: only then is a restarted stream a reboot
  Clock::time_point last_rx_{};   // when the newest valid $S arrived
  Clock::time_point last_hello_{};

  // Commands
  uint16_t cmd_seq_ = 0;
  std::array<Clock::time_point, 64> sent_at_{};   // send time of $M by seq % 64, for latency from ack
  std::array<uint16_t, 64> sent_seq_{};

  // Diagnostics, reset every log period
  struct Stats
  {
    uint64_t ok = 0, gaps = 0, discontinuities = 0, resets = 0, stale = 0, write_fail = 0, non_mbp = 0;
    std::array<uint64_t, 10> errors{};
    double latency_max_ms = 0.0, latency_sum_ms = 0.0;
    uint64_t latency_n = 0;
  } stats_;
  Clock::time_point last_log_{};
};

}  // namespace mosh_b_hardware

#endif  // MOSH_B_HARDWARE__MOSH_B_SYSTEM_HPP_
