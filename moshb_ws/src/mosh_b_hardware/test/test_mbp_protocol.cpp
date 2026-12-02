#include <gtest/gtest.h>

#include <cmath>
#include <fstream>
#include <nlohmann/json.hpp>

#include "mosh_b_hardware/mbp_protocol.hpp"

using json = nlohmann::ordered_json;   // keeps the field order of each expected message
namespace mbp = mosh_b_hardware::mbp;

static const json & vectors()
{
  static json v = [] {
    std::ifstream f(MBP_TEST_VECTORS);
    return json::parse(f);
  }();
  return v;
}

TEST(MbpProtocol, ParseEveryLine)
{
  for (const auto & c : vectors()["parse"]) {
    SCOPED_TRACE(c["name"].get<std::string>());
    mbp::Message m;
    const mbp::Error e = mbp::parse(c["line"].get<std::string>(), m);
    if (c["ok"].get<bool>()) {
      ASSERT_EQ(e, mbp::Error::none) << mbp::to_string(e);
      const json & r = c["result"];
      EXPECT_EQ(std::string(1, m.type), r["type"].get<std::string>());
      std::size_t i = 0;
      for (auto it = r.begin(); it != r.end(); ++it) {
        if (it.key() == "type") continue;
        ASSERT_LT(i, m.fields.size());
        if (it->is_string()) EXPECT_EQ(m.fields[i], it->get<std::string>()[0]) << it.key();
        else EXPECT_EQ(m.fields[i], it->get<int64_t>()) << it.key();
        ++i;
      }
      EXPECT_EQ(i, m.fields.size());
    } else {
      EXPECT_STREQ(mbp::to_string(e), c["error"].get<std::string>().c_str());
    }
  }
}

TEST(MbpProtocol, AssembleStreams)
{
  for (const auto & c : vectors()["stream"]) {
    SCOPED_TRACE(c["name"].get<std::string>());
    mbp::LineAssembler a;
    std::vector<std::optional<std::string>> lines;
    for (const auto & chunk : c["chunks"]) {
      const std::string s = chunk.get<std::string>();
      a.feed(s.data(), s.size(), lines);
    }
    const auto & want = c["lines"];
    ASSERT_EQ(lines.size(), want.size());
    for (std::size_t i = 0; i < lines.size(); ++i) {
      if (want[i].is_null()) EXPECT_FALSE(lines[i].has_value());
      else { ASSERT_TRUE(lines[i].has_value()); EXPECT_EQ(*lines[i], want[i].get<std::string>()); }
    }
    EXPECT_EQ(a.buffered(), c["buffered_after"].get<std::string>());
    EXPECT_EQ(a.junk(), c["junk_dropped"].get<std::size_t>());
  }
}

TEST(MbpProtocol, SeqGapAndTimeWrap)
{
  for (const auto & c : vectors()["seq_gap"]) {
    EXPECT_EQ(mbp::seq_gap(c["prev"].get<uint16_t>(), c["cur"].get<uint16_t>()), c["lost"].get<uint16_t>());
    const std::string meaning = c["meaning"].get<std::string>();
    const uint16_t lost = mbp::seq_gap(c["prev"].get<uint16_t>(), c["cur"].get<uint16_t>());
    EXPECT_EQ(meaning, lost == 0 ? "ok" : lost <= mbp::kMaxGap ? "gap" : "discontinuity");
  }
  for (const auto & c : vectors()["dt_us"])
    EXPECT_EQ(mbp::dt_us(c["prev"].get<uint32_t>(), c["cur"].get<uint32_t>()), c["dt_us"].get<uint32_t>());
}

TEST(MbpProtocol, ResetDetectionIndependentOfUptime)
{
  const uint32_t F = 20000;   // 50 Hz
  // healthy Nano: next frame, lost lines, a 1.5 s stall, the micros() wrap, seq wrapping
  EXPECT_FALSE(mbp::is_reset(100, 2000000, 101, 2000000 + F, F));
  EXPECT_FALSE(mbp::is_reset(100, 2000000, 106, 2000000 + 6 * F + 300, F));
  EXPECT_FALSE(mbp::is_reset(100, 2000000, 175, 2000000 + 75 * F, F));
  EXPECT_FALSE(mbp::is_reset(7, 0xFFFFF000u, 8, 0xFFFFF000u + F, F));
  EXPECT_FALSE(mbp::is_reset(65535, 3000000000u, 0, 3000000000u + F, F));
  EXPECT_FALSE(mbp::is_reset(65530, 3000000000u, 10, 3000000000u + 16 * F, F));
  // a 10-minute gap with a healthy Nano (30000 frames) is not a reset either
  EXPECT_FALSE(mbp::is_reset(1000, 5000000, 31000, 5000000u + 30000u * F, F));
  // reboot after 20 s of uptime (the old "clock backwards" test caught this one too)
  EXPECT_TRUE(mbp::is_reset(1000, 20000000, 75, 1550000, F));
  // reboot after 50 minutes of uptime: the old test missed it (dt wraps to less than half the range)
  EXPECT_TRUE(mbp::is_reset(150000 % 65536, 3000000000u, 75, 1550000, F));
  EXPECT_LT(mbp::dt_us(3000000000u, 1550000), 0x80000000u);   // ... which is why
  // reboot when the old seq was about to wrap
  EXPECT_TRUE(mbp::is_reset(65500, 1310000000u, 80, 1600000, F));
  // reboot right after the micros() wrap
  EXPECT_TRUE(mbp::is_reset(12, 0x00100000u, 70, 1400000, F));
}

TEST(MbpProtocol, EncodeSpeedCommands)
{
  for (const auto & c : vectors()["encode_m"])
    EXPECT_EQ(mbp::encode_speeds(c["seq"].get<uint16_t>(), c["w_l_rad_s"].get<double>(), c["w_r_rad_s"].get<double>()),
              c["line"].get<std::string>());
}

TEST(MbpProtocol, CountsToRadians)
{
  for (const auto & c : vectors()["counts_to_rad"])
    EXPECT_NEAR(mbp::counts_to_rad(c["counts"].get<int64_t>(), c["cpr"].get<int>(), c["invert"].get<bool>()),
                c["position_rad"].get<double>(), 1e-12);
}

TEST(MbpProtocol, RoundTripEveryCommandType)
{
  // Lines the PC sends must parse back to the same fields.
  const std::vector<std::pair<char, std::vector<int64_t>>> cmds = {
    {'M', {7, 1500, -250}}, {'O', {8, 120, -120}}, {'P', {2, 25000, 120000, 0, 12458, 1669, 19}},
    {'G', {1}}, {'T', {1}}, {'H', {}}, {'X', {}}, {'R', {}}, {'W', {}}};
  for (const auto & [type, fields] : cmds) {
    mbp::Message m;
    ASSERT_EQ(mbp::parse(mbp::encode(type, fields), m), mbp::Error::none) << type;
    EXPECT_EQ(m.type, type);
    EXPECT_EQ(m.fields, fields);
  }
}
