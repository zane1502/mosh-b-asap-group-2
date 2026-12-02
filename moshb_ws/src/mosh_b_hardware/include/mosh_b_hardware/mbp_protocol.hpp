// MBP v1, the MoSH-B link protocol, as plain C++ (no ROS).
#ifndef MOSH_B_HARDWARE__MBP_PROTOCOL_HPP_
#define MOSH_B_HARDWARE__MBP_PROTOCOL_HPP_

#include <cstdint>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace mosh_b_hardware::mbp
{

constexpr std::size_t kMaxLine = 80;   // bytes including '$' and the line ending
constexpr int kProtoVersion = 1;

// Flag bits in $S
constexpr uint8_t kFlagEnabled = 1, kFlagWatchdog = 2, kFlagBoot = 4, kFlagRxErr = 8, kFlagSat = 16;

enum class Error
{
  none, no_start, no_star, bad_checksum_format, bad_checksum, unknown_type,
  bad_field_count, bad_number, out_of_range, too_long
};
const char * to_string(Error e);

// One parsed line: its type letter and its fields, in order.
struct Message
{
  char type = 0;
  std::vector<int64_t> fields;
};

// Typed views of the two messages the PC needs most.
struct State   // $S
{
  uint16_t seq = 0;
  uint32_t t_us = 0;
  int32_t enc_l = 0, enc_r = 0;
  int32_t vel_l = 0, vel_r = 0;   // mrad/s, as the firmware PID measured it
  uint16_t ack = 0;
  uint8_t flags = 0;
};
struct Info    // $I
{
  int proto = 0, cpr_l = 0, cpr_r = 0, pid_rate = 0;
};

uint8_t checksum(std::string_view body);
// "$TYPE,f1,f2*HH\n"
std::string encode(char type, const std::vector<int64_t> & fields = {});
// $M with wheel speeds in rad/s, rounded to mrad/s the way std::lround does (halves away from zero).
std::string encode_speeds(uint16_t seq, double left_rad_s, double right_rad_s);

// Parse one complete line ('\r' ignored, '\n' optional).
Error parse(std::string_view line, Message & out);
bool to_state(const Message & m, State & s);
bool to_info(const Message & m, Info & i);

// Lines lost between two consecutive seq numbers (uint16, wraps). 0 = none.
uint16_t seq_gap(uint16_t prev, uint16_t cur);
constexpr uint16_t kMaxGap = 1000;
// Microseconds between two t_us stamps (uint32, wraps every 71.6 min).
uint32_t dt_us(uint32_t prev, uint32_t cur);

// Did the Nano reboot between two state lines?
constexpr uint32_t kResetToleranceUs = 500000;
bool is_reset(uint16_t prev_seq, uint32_t prev_t_us, uint16_t cur_seq, uint32_t cur_t_us, uint32_t frame_us);

// Wheel angle from encoder counts.
inline double counts_to_rad(int64_t counts, int cpr, bool invert)
{
  const double r = static_cast<double>(counts) * 2.0 * 3.14159265358979323846 / cpr;
  return invert ? -r : r;
}

class LineAssembler
{
public:
  // Appends the complete lines found in data to out.
  void feed(const char * data, std::size_t n, std::vector<std::optional<std::string>> & out);
  const std::string & buffered() const { return buf_; }
  std::size_t junk() const { return junk_; }

private:
  std::string buf_;
  bool overflow_ = false;
  std::size_t junk_ = 0;
};

}  // namespace mosh_b_hardware::mbp

#endif  // MOSH_B_HARDWARE__MBP_PROTOCOL_HPP_
