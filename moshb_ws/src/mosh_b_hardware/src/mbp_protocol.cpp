#include "mosh_b_hardware/mbp_protocol.hpp"

#include <cmath>
#include <limits>
#include <utility>

namespace mosh_b_hardware::mbp
{

namespace
{

constexpr int64_t I32MIN = std::numeric_limits<int32_t>::min();
constexpr int64_t I32MAX = std::numeric_limits<int32_t>::max();
constexpr int64_t U16MAX = 65535, U32MAX = 4294967295LL;

struct Field { int64_t lo, hi; bool text = false; };
struct Spec { char type; std::vector<Field> f; };

// Every message type, with each field's range (handbook 3.2 and 3.3).
const std::vector<Spec> & specs()
{
  static const std::vector<Spec> s = {
    {'S', {{0, U16MAX}, {0, U32MAX}, {I32MIN, I32MAX}, {I32MIN, I32MAX}, {I32MIN, I32MAX}, {I32MIN, I32MAX},
           {0, U16MAX}, {0, 255}}},
    {'I', {{0, 255}, {1, I32MAX}, {1, I32MAX}, {1, 1000}}},
    {'A', {{0, 0, true}, {0, 255}}},
    {'D', {{0, U16MAX}, {0, U32MAX}, {I32MIN, I32MAX}, {I32MIN, I32MAX}, {-255, 255}, {-255, 255},
           {I32MIN, I32MAX}, {I32MIN, I32MAX}}},
    {'K', {{0, 1}, {I32MIN, I32MAX}, {I32MIN, I32MAX}, {I32MIN, I32MAX}, {I32MIN, I32MAX}, {I32MIN, I32MAX},
           {0, 255}}},
    {'M', {{0, U16MAX}, {I32MIN, I32MAX}, {I32MIN, I32MAX}}},
    {'P', {{0, 2}, {I32MIN, I32MAX}, {I32MIN, I32MAX}, {I32MIN, I32MAX}, {I32MIN, I32MAX}, {I32MIN, I32MAX},
           {0, 255}}},
    {'O', {{0, U16MAX}, {-255, 255}, {-255, 255}}},
    {'T', {{0, 1}}},
    {'G', {{0, 1}}},
    {'R', {}}, {'H', {}}, {'X', {}}, {'W', {}},
  };
  return s;
}

int hex_value(char c)
{
  if (c >= '0' && c <= '9') return c - '0';
  if (c >= 'A' && c <= 'F') return c - 'A' + 10;
  if (c >= 'a' && c <= 'f') return c - 'a' + 10;
  return -1;
}

// Strict decimal integer: optional '-', then digits only.
bool parse_int(std::string_view t, int64_t & v)
{
  std::size_t i = 0;
  bool neg = false;
  if (!t.empty() && t[0] == '-') { neg = true; i = 1; }
  if (i >= t.size() || t.size() - i > 10) return false;   // more than 10 digits cannot fit 32 bits
  int64_t x = 0;
  for (; i < t.size(); ++i) {
    if (t[i] < '0' || t[i] > '9') return false;
    x = x * 10 + (t[i] - '0');
  }
  v = neg ? -x : x;
  return true;
}

}  // namespace

const char * to_string(Error e)
{
  switch (e) {
    case Error::none: return "none";
    case Error::no_start: return "no_start";
    case Error::no_star: return "no_star";
    case Error::bad_checksum_format: return "bad_checksum_format";
    case Error::bad_checksum: return "bad_checksum";
    case Error::unknown_type: return "unknown_type";
    case Error::bad_field_count: return "bad_field_count";
    case Error::bad_number: return "bad_number";
    case Error::out_of_range: return "out_of_range";
    case Error::too_long: return "too_long";
  }
  return "?";
}

uint8_t checksum(std::string_view body)
{
  uint8_t c = 0;
  for (char ch : body) c ^= static_cast<uint8_t>(ch);
  return c;
}

std::string encode(char type, const std::vector<int64_t> & fields)
{
  std::string body(1, type);
  for (int64_t f : fields) { body += ','; body += std::to_string(f); }
  static const char * hex = "0123456789ABCDEF";
  const uint8_t c = checksum(body);
  std::string line = "$" + body + "*";
  line += hex[c >> 4];
  line += hex[c & 0x0f];
  line += '\n';
  return line;
}

std::string encode_speeds(uint16_t seq, double left_rad_s, double right_rad_s)
{
  return encode('M', {seq, std::lround(left_rad_s * 1000.0), std::lround(right_rad_s * 1000.0)});
}

Error parse(std::string_view raw, Message & out)
{
  if (raw.size() > kMaxLine) return Error::too_long;
  std::string s;
  s.reserve(raw.size());
  for (char c : raw) if (c != '\r') s += c;
  if (!s.empty() && s.back() == '\n') s.pop_back();
  if (s.empty() || s[0] != '$') return Error::no_start;
  const std::size_t star = s.rfind('*');
  if (star == std::string::npos) return Error::no_star;
  const std::string_view body(s.data() + 1, star - 1);
  const std::string_view hh(s.data() + star + 1, s.size() - star - 1);
  if (hh.size() != 2 || hex_value(hh[0]) < 0 || hex_value(hh[1]) < 0) return Error::bad_checksum_format;
  if (checksum(body) != static_cast<uint8_t>(hex_value(hh[0]) * 16 + hex_value(hh[1]))) return Error::bad_checksum;

  // Split body on ','
  std::vector<std::string_view> parts;
  std::size_t start = 0;
  for (std::size_t i = 0; i <= body.size(); ++i) {
    if (i == body.size() || body[i] == ',') {
      parts.emplace_back(body.substr(start, i - start));
      start = i + 1;
    }
  }
  if (parts.empty() || parts[0].size() != 1) return Error::unknown_type;
  const Spec * spec = nullptr;
  for (const Spec & sp : specs()) if (sp.type == parts[0][0]) spec = &sp;
  if (!spec) return Error::unknown_type;
  if (parts.size() - 1 != spec->f.size()) return Error::bad_field_count;

  Message m;
  m.type = spec->type;
  for (std::size_t i = 0; i < spec->f.size(); ++i) {
    const std::string_view t = parts[i + 1];
    const Field & f = spec->f[i];
    if (f.text) {
      const bool letter = t.size() == 1 && ((t[0] >= 'A' && t[0] <= 'Z') || (t[0] >= 'a' && t[0] <= 'z'));
      if (!letter) return Error::bad_number;
      m.fields.push_back(t[0]);
      continue;
    }
    int64_t v;
    if (!parse_int(t, v)) return Error::bad_number;
    if (v < f.lo || v > f.hi) return Error::out_of_range;
    m.fields.push_back(v);
  }
  out = std::move(m);
  return Error::none;
}

bool to_state(const Message & m, State & s)
{
  if (m.type != 'S' || m.fields.size() != 8) return false;
  const auto & f = m.fields;
  s.seq = static_cast<uint16_t>(f[0]);
  s.t_us = static_cast<uint32_t>(f[1]);
  s.enc_l = static_cast<int32_t>(f[2]);
  s.enc_r = static_cast<int32_t>(f[3]);
  s.vel_l = static_cast<int32_t>(f[4]);
  s.vel_r = static_cast<int32_t>(f[5]);
  s.ack = static_cast<uint16_t>(f[6]);
  s.flags = static_cast<uint8_t>(f[7]);
  return true;
}

bool to_info(const Message & m, Info & i)
{
  if (m.type != 'I' || m.fields.size() != 4) return false;
  i.proto = static_cast<int>(m.fields[0]);
  i.cpr_l = static_cast<int>(m.fields[1]);
  i.cpr_r = static_cast<int>(m.fields[2]);
  i.pid_rate = static_cast<int>(m.fields[3]);
  return true;
}

uint16_t seq_gap(uint16_t prev, uint16_t cur)
{
  return static_cast<uint16_t>(cur - prev - 1);   // unsigned arithmetic wraps at 65536
}

uint32_t dt_us(uint32_t prev, uint32_t cur)
{
  return cur - prev;                              // wraps at 2^32
}

bool is_reset(uint16_t prev_seq, uint32_t prev_t_us, uint16_t cur_seq, uint32_t cur_t_us, uint32_t frame_us)
{
  const uint64_t frames = static_cast<uint64_t>(seq_gap(prev_seq, cur_seq)) + 1;   // 1 .. 65536
  const uint64_t expected = frames * frame_us;
  const uint64_t actual = dt_us(prev_t_us, cur_t_us);
  const uint64_t diff = expected > actual ? expected - actual : actual - expected;
  return diff > kResetToleranceUs;
}

void LineAssembler::feed(const char * data, std::size_t n, std::vector<std::optional<std::string>> & out)
{
  for (std::size_t i = 0; i < n; ++i) {
    const char b = data[i];
    if (b == '$') {
      if (!buf_.empty() || overflow_) ++junk_;
      buf_.assign(1, '$');
      overflow_ = false;
    } else if (b == '\n') {
      if (overflow_) out.emplace_back(std::nullopt);
      else if (!buf_.empty()) out.emplace_back(buf_);
      buf_.clear();
      overflow_ = false;
    } else if (!overflow_) {
      buf_ += b;
      if (buf_.size() >= kMaxLine) { overflow_ = true; buf_.clear(); }
    }
  }
}

}  // namespace mosh_b_hardware::mbp
