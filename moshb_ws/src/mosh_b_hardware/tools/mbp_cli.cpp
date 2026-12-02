// mbp_cli: open the port, handshake, print 20 parsed $S lines, stop the stream.
#include <chrono>
#include <cstdio>
#include <string>
#include <thread>

#include "mosh_b_hardware/mbp_protocol.hpp"
#include "mosh_b_hardware/serial_port.hpp"

namespace mbp = mosh_b_hardware::mbp;
using Clock = std::chrono::steady_clock;

int main(int argc, char ** argv)
{
  if (argc < 2) { std::fprintf(stderr, "usage: mbp_cli DEVICE [BAUD]\n"); return 2; }
  mosh_b_hardware::SerialPort port;
  if (!port.open(argv[1], argc > 2 ? std::stoi(argv[2]) : 115200)) {
    std::fprintf(stderr, "open failed: %s\n", port.error().c_str());
    return 1;
  }
  mbp::LineAssembler assembler;
  std::vector<std::optional<std::string>> lines;
  char buf[512];
  int states = 0;
  bool have_info = false;
  auto next_hello = Clock::now();
  const auto deadline = Clock::now() + std::chrono::seconds(6);
  double worst_read_us = 0;
  while (states < 20 && Clock::now() < deadline) {
    if (!have_info && Clock::now() >= next_hello) {   // the Nano reboots when the port opens: keep asking
      port.write_all(mbp::encode('H'));
      next_hello = Clock::now() + std::chrono::milliseconds(250);
    }
    const auto t0 = Clock::now();
    const long n = port.read_some(buf, sizeof(buf));
    worst_read_us = std::max(worst_read_us, std::chrono::duration<double, std::micro>(Clock::now() - t0).count());
    if (n < 0) { std::fprintf(stderr, "read failed: %s\n", port.error().c_str()); return 1; }
    lines.clear();
    assembler.feed(buf, static_cast<std::size_t>(n), lines);
    for (const auto & l : lines) {
      if (!l) continue;
      mbp::Message m;
      if (mbp::parse(*l, m) != mbp::Error::none) continue;
      mbp::Info info;
      mbp::State s;
      if (mbp::to_info(m, info)) {
        have_info = true;
        std::printf("$I proto %d  cpr %d/%d  pid_rate %d Hz\n", info.proto, info.cpr_l, info.cpr_r, info.pid_rate);
      } else if (mbp::to_state(m, s) && have_info) {
        std::printf("$S seq %5u  t %10.6f s  enc %8d %8d  vel %7.3f %7.3f rad/s  ack %u  flags %u\n", s.seq,
                    s.t_us / 1e6, s.enc_l, s.enc_r, s.vel_l / 1000.0, s.vel_r / 1000.0, s.ack, s.flags);
        ++states;
      }
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
  }
  port.write_all(mbp::encode('X'));
  std::printf("%d state lines; slowest read_some() call %.1f us\n", states, worst_read_us);
  return states == 20 ? 0 : 1;
}
