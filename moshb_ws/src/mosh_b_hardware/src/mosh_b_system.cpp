#include "mosh_b_hardware/mosh_b_system.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <thread>
#include <tuple>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "rclcpp/rclcpp.hpp"

namespace mosh_b_hardware
{

using hardware_interface::return_type;

namespace
{
double ms_since(std::chrono::steady_clock::time_point t)
{
  return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t).count();
}

std::string param(const hardware_interface::HardwareInfo & info, const std::string & key, const std::string & dflt = "")
{
  const auto it = info.hardware_parameters.find(key);
  return it == info.hardware_parameters.end() ? dflt : it->second;
}
}  // namespace

// ==== lifecycle

#if MOSH_B_PARAMS_INIT
hardware_interface::CallbackReturn MoshBSystem::on_init(
  const hardware_interface::HardwareComponentInterfaceParams & params)
{
  if (SystemInterface::on_init(params) != CallbackReturn::SUCCESS) return CallbackReturn::ERROR;
#else
hardware_interface::CallbackReturn MoshBSystem::on_init(const hardware_interface::HardwareInfo & hw_info)
{
  if (SystemInterface::on_init(hw_info) != CallbackReturn::SUCCESS) return CallbackReturn::ERROR;
#endif

  // Parameters from the xacro's <hardware><param> tags.
  try {
    p_.device = param(info_, "device");
    p_.baud = std::stoi(param(info_, "baud_rate", "115200"));
    p_.pid_rate = std::stoi(param(info_, "pid_rate", "50"));
    p_.max_wheel_speed = std::stod(param(info_, "max_wheel_speed", "6.0"));
    p_.stale_warn_ms = std::stoi(param(info_, "stale_warn_ms", "100"));
    p_.stale_error_ms = std::stoi(param(info_, "stale_error_ms", "2000"));
    p_.handshake_timeout_ms = std::stoi(param(info_, "handshake_timeout_ms", "3000"));
    wheels_[0].joint = param(info_, "left_wheel_joint");
    wheels_[1].joint = param(info_, "right_wheel_joint");
    wheels_[0].cpr = std::stoi(param(info_, "cpr_left"));
    wheels_[1].cpr = std::stoi(param(info_, "cpr_right"));
    wheels_[0].invert = param(info_, "invert_left", "false") == "true";
    wheels_[1].invert = param(info_, "invert_right", "false") == "true";
    if (!param(info_, "kp").empty()) {   // gains are all or nothing
      p_.gains = std::array<double, 6>{
        std::stod(param(info_, "kp")), std::stod(param(info_, "ki")), std::stod(param(info_, "kd")),
        std::stod(param(info_, "kff")), std::stod(param(info_, "kff2", "0")), std::stod(param(info_, "min_pwm"))};
    }
  } catch (const std::exception & e) {
    RCLCPP_FATAL(get_logger(), "Bad or missing <param> in the ros2_control xacro: %s", e.what());
    return CallbackReturn::ERROR;
  }
  if (p_.device.empty() || wheels_[0].cpr <= 0 || wheels_[1].cpr <= 0) {
    RCLCPP_FATAL(get_logger(), "device, cpr_left and cpr_right are required <param>s.");
    return CallbackReturn::ERROR;
  }

  // Each wheel joint: one velocity command, position + velocity states (what diff_drive_controller needs).
  for (Wheel & w : wheels_) {
    const auto j = std::find_if(info_.joints.begin(), info_.joints.end(),
                                [&](const auto & c) { return c.name == w.joint; });
    if (j == info_.joints.end()) {
      RCLCPP_FATAL(get_logger(), "Joint '%s' (left_wheel_joint / right_wheel_joint) is not in <ros2_control>.",
                   w.joint.c_str());
      return CallbackReturn::ERROR;
    }
    const bool cmd_ok = j->command_interfaces.size() == 1 &&
                        j->command_interfaces[0].name == hardware_interface::HW_IF_VELOCITY;
    const bool st_ok = j->state_interfaces.size() == 2 &&
                       j->state_interfaces[0].name == hardware_interface::HW_IF_POSITION &&
                       j->state_interfaces[1].name == hardware_interface::HW_IF_VELOCITY;
    if (!cmd_ok || !st_ok) {
      RCLCPP_FATAL(get_logger(), "Joint '%s' needs exactly: command velocity; state position, velocity.",
                   w.joint.c_str());
      return CallbackReturn::ERROR;
    }
  }
  RCLCPP_INFO(get_logger(), "MoSH-B hardware: %s @ %d baud, wheels %s / %s, CPR %d / %d, %s gains", p_.device.c_str(),
              p_.baud, wheels_[0].joint.c_str(), wheels_[1].joint.c_str(), wheels_[0].cpr, wheels_[1].cpr,
              p_.gains ? "xacro" : "Nano EEPROM");
  return CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn MoshBSystem::on_configure(const rclcpp_lifecycle::State &)
{
  configured_ = false;
  if (!port_.open(p_.device, p_.baud)) {
    RCLCPP_FATAL(get_logger(), "Cannot open %s: %s (is ROS the only program using it? are you in 'dialout'?)",
                 p_.device.c_str(), port_.error().c_str());
    return CallbackReturn::ERROR;
  }
  // Over USB, opening the port resets the Nano (DTR) and its bootloader ignores input for about half a second.
  const auto start = Clock::now();
  mbp::Info info;
  bool got = false;
  while (!got && ms_since(start) < p_.handshake_timeout_ms) {
    if (!send(mbp::encode('H'))) break;
    mbp::Message m;
    if (wait_for('I', 250, &m)) got = mbp::to_info(m, info);
  }
  if (!got) {
    RCLCPP_FATAL(get_logger(), "No $I reply from %s within %d ms: is firmware v2 (MBP v1) flashed?",
                 p_.device.c_str(), p_.handshake_timeout_ms);
    port_.close();
    return CallbackReturn::ERROR;
  }
  // The firmware tells us how it is configured; refuse to run with numbers that disagree (handbook P8).
  if (info.proto != mbp::kProtoVersion || info.cpr_l != wheels_[0].cpr || info.cpr_r != wheels_[1].cpr ||
      info.pid_rate != p_.pid_rate) {
    RCLCPP_FATAL(get_logger(),
                 "Firmware/xacro mismatch: Nano says proto %d, CPR %d/%d, %d Hz; xacro says proto %d, CPR %d/%d, %d Hz.",
                 info.proto, info.cpr_l, info.cpr_r, info.pid_rate, mbp::kProtoVersion, wheels_[0].cpr,
                 wheels_[1].cpr, p_.pid_rate);
    port_.close();
    return CallbackReturn::ERROR;
  }
  // A tuning tool that crashed may have left the $D tuning stream on (nothing reboots the Nano over a UART).
  send(mbp::encode('T', {0}));
  configured_ = true;
  RCLCPP_INFO(get_logger(), "Nano answered in %.0f ms: proto %d, CPR %d/%d, %d Hz.", ms_since(start), info.proto,
              info.cpr_l, info.cpr_r, info.pid_rate);
  return CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn MoshBSystem::on_activate(const rclcpp_lifecycle::State &)
{
  bind_interfaces();
  for (Wheel & w : wheels_) {
    w.offset = 0;
    w.velocity = 0.0;
  }
  if (p_.gains) {
    const auto & g = *p_.gains;
    send(mbp::encode('P', {2, std::lround(g[0] * 1000), std::lround(g[1] * 1000), std::lround(g[2] * 1000),
                           std::lround(g[3] * 1000), std::lround(g[4] * 1000), std::lround(g[5])}));
    if (!wait_for('A', 500)) RCLCPP_WARN(get_logger(), "No $A for the gains; the Nano keeps its EEPROM gains.");
  }
  // Start from a fresh state line, so the first velocity is 0 and positions start where the wheels are.
  active_ = false;
  have_state_ = false;
  vel_pending_ = false;
  const auto start = Clock::now();
  while (!have_state_ && ms_since(start) < 500) {
    drain();
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  if (!have_state_) {
    RCLCPP_FATAL(get_logger(), "No $S state lines after the handshake.");
    return CallbackReturn::ERROR;
  }
  publish_states(true);
  zero_commands();
  stop_wheels();
  last_log_ = Clock::now();
  active_ = true;
  RCLCPP_INFO(get_logger(), "Active. Wheel positions start at %.3f / %.3f rad.", wheels_[0].position,
              wheels_[1].position);
  return CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn MoshBSystem::on_deactivate(const rclcpp_lifecycle::State &)
{
  active_ = false;
  stop_wheels();
  return CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn MoshBSystem::on_cleanup(const rclcpp_lifecycle::State &)
{
  if (port_.is_open()) {
    send(mbp::encode('X'));
    port_.close();
  }
  configured_ = false;
  active_ = false;
  return CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn MoshBSystem::on_error(const rclcpp_lifecycle::State &)
{
  if (port_.is_open()) {
    stop_wheels();     // the firmware watchdog would stop them anyway within 300 ms
    port_.close();
  }
  configured_ = false;
  active_ = false;
  return CallbackReturn::SUCCESS;
}

// ==== the cycle

hardware_interface::return_type MoshBSystem::read(const rclcpp::Time &, const rclcpp::Duration &)
{
  const uint16_t seq_before = last_.seq;
  const bool had_before = have_state_;
  if (!drain()) {
    RCLCPP_ERROR(get_logger(), "Serial port failed: %s", port_.error().c_str());
    return return_type::ERROR;
  }

  const bool fresh = have_state_ && (!had_before || last_.seq != seq_before);
  if (fresh) {
    if (vel_pending_) {
      const uint32_t dt = mbp::dt_us(vel_from_.t_us, last_.t_us);
      if (dt > 0 && dt < 1000000) {
        const double s = 1e6 / dt;
        wheels_[0].velocity = mbp::counts_to_rad(last_.enc_l - vel_from_.enc_l, wheels_[0].cpr, wheels_[0].invert) * s;
        wheels_[1].velocity = mbp::counts_to_rad(last_.enc_r - vel_from_.enc_r, wheels_[1].cpr, wheels_[1].invert) * s;
      }
    }
    vel_from_ = last_;
    vel_pending_ = true;
  }

  // Stale stream: the link (USB or UART) stalled or the Nano reset (after a reset it is silent until it hears $H).
  const double age = ms_since(last_rx_);
  if (age > p_.stale_warn_ms) {
    wheels_[0].velocity = wheels_[1].velocity = 0.0;
    ++stats_.stale;
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000, "No state from the Nano for %.0f ms.", age);
    if (ms_since(last_hello_) > 250) {
      send(mbp::encode('H'));
      last_hello_ = Clock::now();
    }
  }
  if (age > p_.stale_error_ms) {
    RCLCPP_ERROR(get_logger(), "No state from the Nano for %.0f ms (limit %d): stopping.", age, p_.stale_error_ms);
    return return_type::ERROR;
  }

  publish_states();
  log_diagnostics();
  return return_type::OK;
}

hardware_interface::return_type MoshBSystem::write(const rclcpp::Time &, const rclcpp::Duration &)
{
  std::array<double, 2> cmd{0.0, 0.0};
  for (std::size_t i = 0; i < 2; ++i) {
    double c = command(i);
    if (!std::isfinite(c)) c = 0.0;                         // NaN until a controller writes something
    cmd[i] = std::clamp(c, -p_.max_wheel_speed, p_.max_wheel_speed);
  }
  cmd_seq_ = static_cast<uint16_t>(cmd_seq_ + 1);
  sent_seq_[cmd_seq_ % 64] = cmd_seq_;
  sent_at_[cmd_seq_ % 64] = Clock::now();
  if (!send(mbp::encode_speeds(cmd_seq_, cmd[0], cmd[1]))) {
    ++stats_.write_fail;
    if (!port_.is_open()) return return_type::ERROR;
  }
  return return_type::OK;
}

// ==== ros2_control interfaces

#if MOSH_B_HANDLE_API
void MoshBSystem::bind_interfaces()
{
  for (Wheel & w : wheels_) {
    w.pos_handle = get_state_interface_handle(w.joint + "/" + hardware_interface::HW_IF_POSITION);
    w.vel_handle = get_state_interface_handle(w.joint + "/" + hardware_interface::HW_IF_VELOCITY);
    w.cmd_handle = get_command_interface_handle(w.joint + "/" + hardware_interface::HW_IF_VELOCITY);
  }
}

void MoshBSystem::publish_states(bool zero_velocity)
{
  for (Wheel & w : wheels_) {
    std::ignore = set_state(w.pos_handle, w.position, true);
    std::ignore = set_state(w.vel_handle, zero_velocity ? 0.0 : w.velocity, true);
  }
}

double MoshBSystem::command(std::size_t i)
{
  double c = 0.0;
  std::ignore = get_command(wheels_[i].cmd_handle, c, true);
  return c;
}

void MoshBSystem::zero_commands()
{
  for (Wheel & w : wheels_) std::ignore = set_command(w.cmd_handle, 0.0, true);
}
#else
#  pragma GCC diagnostic push
#  pragma GCC diagnostic ignored "-Wdeprecated-declarations"
std::vector<hardware_interface::StateInterface> MoshBSystem::export_state_interfaces()
{
  std::vector<hardware_interface::StateInterface> out;
  for (Wheel & w : wheels_) {
    out.emplace_back(w.joint, hardware_interface::HW_IF_POSITION, &w.state_pos);
    out.emplace_back(w.joint, hardware_interface::HW_IF_VELOCITY, &w.state_vel);
  }
  return out;
}

std::vector<hardware_interface::CommandInterface> MoshBSystem::export_command_interfaces()
{
  std::vector<hardware_interface::CommandInterface> out;
  for (Wheel & w : wheels_) out.emplace_back(w.joint, hardware_interface::HW_IF_VELOCITY, &w.cmd);
  return out;
}
#  pragma GCC diagnostic pop

void MoshBSystem::bind_interfaces() {}   // the exported doubles are the binding

void MoshBSystem::publish_states(bool zero_velocity)
{
  for (Wheel & w : wheels_) {
    w.state_pos = w.position;
    w.state_vel = zero_velocity ? 0.0 : w.velocity;
  }
}

double MoshBSystem::command(std::size_t i) { return wheels_[i].cmd; }

void MoshBSystem::zero_commands()
{
  for (Wheel & w : wheels_) w.cmd = 0.0;
}
#endif

// ==== helpers

bool MoshBSystem::drain()
{
  char buf[512];
  for (int k = 0; k < 16; ++k) {           // at most 8 KB per call; the stream brings about 2.4 KB/s
    const long n = port_.read_some(buf, sizeof(buf));
    if (n < 0) return false;
    if (n == 0) break;
    lines_.clear();
    assembler_.feed(buf, static_cast<std::size_t>(n), lines_);
    for (const auto & l : lines_) {
      if (!l) { ++stats_.errors[static_cast<int>(mbp::Error::too_long)]; continue; }
      mbp::Message m;
      const mbp::Error e = mbp::parse(*l, m);
      if (e == mbp::Error::no_start) { ++stats_.non_mbp; continue; }   // legacy/debug text: ignore
      if (e != mbp::Error::none) { ++stats_.errors[static_cast<int>(e)]; continue; }
      mbp::State s;
      if (mbp::to_state(m, s)) {
        handle_state(s);
      } else if (m.type == 'I' && configured_) {
        // An $I after the handshake is the Nano answering one of our re-hellos (sent while the stream was quiet).
      } else if (m.type == 'I' || m.type == 'A' || m.type == 'K') {
        if (replies_.size() < 8) replies_.push_back(m);
      }
    }
  }
  return true;
}

void MoshBSystem::handle_state(const mbp::State & s)
{
  bool reset_now = false;
  if (active_ && have_state_ && mbp::is_reset(last_.seq, last_.t_us, s.seq, s.t_us, 1000000u / static_cast<uint32_t>(p_.pid_rate))) {
    handle_reset("its frame counter and clock restarting");
    reset_now = true;
  }
  if (have_state_) {
    const uint16_t lost = mbp::seq_gap(last_.seq, s.seq);
    if (lost > mbp::kMaxGap) {
      ++stats_.discontinuities;
      vel_pending_ = false;                // do not compute a velocity across a discontinuity
    } else {
      stats_.gaps += lost;
    }
  }
  // BOOT is set until the Nano accepts its first $M after power-up.
  if (s.flags & mbp::kFlagBoot) {
    if (active_ && boot_cleared_ && have_state_ && !reset_now) handle_reset("the BOOT flag");
  } else {
    boot_cleared_ = true;
  }
  // Latency: time from sending $M number `ack` to seeing it acknowledged.
  const std::size_t slot = s.ack % 64;
  if (sent_seq_[slot] == s.ack && sent_at_[slot] != Clock::time_point{}) {
    const double ms = std::chrono::duration<double, std::milli>(Clock::now() - sent_at_[slot]).count();
    stats_.latency_max_ms = std::max(stats_.latency_max_ms, ms);
    stats_.latency_sum_ms += ms;
    ++stats_.latency_n;
    sent_at_[slot] = Clock::time_point{};
  }
  wheels_[0].last_enc = s.enc_l;
  wheels_[1].last_enc = s.enc_r;
  for (Wheel & w : wheels_)
    w.position = mbp::counts_to_rad(w.offset + w.last_enc, w.cpr, w.invert);
  last_ = s;
  have_state_ = true;
  last_rx_ = Clock::now();
  ++stats_.ok;
}

void MoshBSystem::handle_reset(const char * why)
{
  // The Nano's counts restart at 0.
  for (Wheel & w : wheels_) {
    w.offset += w.last_enc;
    w.last_enc = 0;
  }
  vel_pending_ = false;
  boot_cleared_ = false;
  ++stats_.resets;
  RCLCPP_WARN(get_logger(), "The Nano reset (detected by %s). Positions kept continuous; re-sending gains.", why);
  if (p_.gains) {
    const auto & g = *p_.gains;
    send(mbp::encode('P', {2, std::lround(g[0] * 1000), std::lround(g[1] * 1000), std::lround(g[2] * 1000),
                           std::lround(g[3] * 1000), std::lround(g[4] * 1000), std::lround(g[5])}));
  }
}

bool MoshBSystem::send(const std::string & line)
{
  if (!port_.is_open()) return false;
  return port_.write_all(line);
}

bool MoshBSystem::wait_for(char type, int timeout_ms, mbp::Message * out)
{
  const auto start = Clock::now();
  while (ms_since(start) < timeout_ms) {
    if (!drain()) return false;
    for (auto it = replies_.begin(); it != replies_.end(); ++it) {
      if (it->type == type) {
        if (out) *out = *it;
        replies_.erase(it);
        return true;
      }
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  return false;
}

void MoshBSystem::stop_wheels()
{
  for (int i = 0; i < 2; ++i) {           // twice: it costs nothing and survives one corrupted line
    cmd_seq_ = static_cast<uint16_t>(cmd_seq_ + 1);
    send(mbp::encode_speeds(cmd_seq_, 0.0, 0.0));
  }
}

void MoshBSystem::log_diagnostics()
{
  if (ms_since(last_log_) < 10000) return;
  uint64_t errors = 0;
  for (auto e : stats_.errors) errors += e;
  const double avg = stats_.latency_n ? stats_.latency_sum_ms / stats_.latency_n : 0.0;
  const bool trouble = errors || stats_.gaps || stats_.resets || stats_.stale || stats_.write_fail ||
                       stats_.discontinuities;
  if (trouble) {
    RCLCPP_WARN(get_logger(),
                "Link, last 10 s: %lu ok, %lu bad (checksum %lu), %lu lost, %lu discontinuities, %lu resets, "
                "%lu stale cycles, %lu write failures; command latency %.1f ms avg, %.1f max",
                stats_.ok, errors, stats_.errors[static_cast<int>(mbp::Error::bad_checksum)], stats_.gaps,
                stats_.discontinuities, stats_.resets, stats_.stale, stats_.write_fail, avg, stats_.latency_max_ms);
  } else {
    RCLCPP_INFO(get_logger(), "Link, last 10 s: %lu state lines, no errors; command latency %.1f ms avg, %.1f max",
                stats_.ok, avg, stats_.latency_max_ms);
  }
  stats_ = Stats{};
  last_log_ = Clock::now();
}

}  // namespace mosh_b_hardware

PLUGINLIB_EXPORT_CLASS(mosh_b_hardware::MoshBSystem, hardware_interface::SystemInterface)
