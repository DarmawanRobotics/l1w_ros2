// l1w_pile_bridge: owns the charging pile's link on the motion computer and talks UDP JSON to
// l1w_driver on the Jetson (protocol: include/l1w_pile_bridge/protocol.hpp).
//
//   l1w_pile_bridge --driver-ip 192.168.234.234 [--command-port 8090] [--state-port 8091]
//                   [--rate 10] [--fake]
//
// With the vendor's pile SDK (built with -DCHARGE_PILE_SDK_DIR) it talks to the pile; --fake
// runs a simulated pile instead (the only choice in a build without the SDK).

#include <arpa/inet.h>
#include <netinet/in.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <string>

#include "l1w_pile_bridge/bridge_core.hpp"

namespace l1w_pile_bridge
{
// vendor_backend.cpp, only in a build with the pile SDK
std::unique_ptr<PileBackend> make_vendor_backend();
bool have_vendor_backend();
}  // namespace l1w_pile_bridge

namespace
{
std::atomic<bool> g_stop{false};

void on_signal(int) {g_stop = true;}

double now_s()
{
  return std::chrono::duration<double>(
    std::chrono::steady_clock::now().time_since_epoch()).count();
}

struct Options
{
  std::string driver_ip;
  int command_port{8090};
  int state_port{8091};
  double rate{10.0};
  bool fake{false};
};

void usage()
{
  std::fprintf(
    stderr,
    "usage: l1w_pile_bridge --driver-ip <ip> [--command-port 8090] [--state-port 8091] "
    "[--rate 10] [--fake]\n");
}

bool parse_options(int argc, char ** argv, Options & o)
{
  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    const bool has_value = i + 1 < argc;
    if (a == "--driver-ip" && has_value) {
      o.driver_ip = argv[++i];
    } else if (a == "--command-port" && has_value) {
      o.command_port = std::atoi(argv[++i]);
    } else if (a == "--state-port" && has_value) {
      o.state_port = std::atoi(argv[++i]);
    } else if (a == "--rate" && has_value) {
      o.rate = std::atof(argv[++i]);
    } else if (a == "--fake") {
      o.fake = true;
    } else {
      return false;
    }
  }
  return !o.driver_ip.empty() && o.command_port > 0 && o.state_port > 0 && o.rate > 0.0;
}
}  // namespace

int main(int argc, char ** argv)
{
  using l1w_pile_bridge::BridgeCore;
  using l1w_pile_bridge::FakePile;
  Options opt;
  if (!parse_options(argc, argv, opt)) {
    usage();
    return 2;
  }
  std::signal(SIGINT, on_signal);
  std::signal(SIGTERM, on_signal);

  std::unique_ptr<l1w_pile_bridge::PileBackend> pile;
  FakePile * fake = nullptr;
  if (!opt.fake && !l1w_pile_bridge::have_vendor_backend()) {
    std::fprintf(
      stderr, "l1w_pile_bridge: built without the pile SDK (CHARGE_PILE_SDK_DIR): only --fake\n");
    return 2;
  }
  if (opt.fake) {
    auto f = std::make_unique<FakePile>();
    fake = f.get();
    pile = std::move(f);
    std::fprintf(stderr, "l1w_pile_bridge: simulated pile\n");
  } else {
    // the vendor SDK stops the platform's use of the pile's port and sets the Bluetooth up
    pile = l1w_pile_bridge::make_vendor_backend();
  }

  const int sock = socket(AF_INET, SOCK_DGRAM, 0);
  if (sock < 0) {
    std::perror("socket");
    return 1;
  }
  sockaddr_in bind_addr{};
  bind_addr.sin_family = AF_INET;
  bind_addr.sin_addr.s_addr = htonl(INADDR_ANY);
  bind_addr.sin_port = htons(static_cast<uint16_t>(opt.command_port));
  if (bind(sock, reinterpret_cast<sockaddr *>(&bind_addr), sizeof(bind_addr)) < 0) {
    std::perror("bind");
    return 1;
  }
  sockaddr_in driver{};
  driver.sin_family = AF_INET;
  driver.sin_port = htons(static_cast<uint16_t>(opt.state_port));
  if (inet_pton(AF_INET, opt.driver_ip.c_str(), &driver.sin_addr) != 1) {
    std::fprintf(stderr, "l1w_pile_bridge: bad --driver-ip %s\n", opt.driver_ip.c_str());
    return 2;
  }
  std::fprintf(
    stderr, "l1w_pile_bridge: commands on :%d from %s, state to %s:%d at %.0f Hz\n",
    opt.command_port, opt.driver_ip.c_str(), opt.driver_ip.c_str(), opt.state_port, opt.rate);

  BridgeCore core(opt.driver_ip);
  const double period = 1.0 / opt.rate;
  double next_state = now_s();
  while (!g_stop) {
    const double wait = next_state - now_s();
    pollfd pfd{sock, POLLIN, 0};
    const int ready = poll(&pfd, 1, wait > 0.0 ? static_cast<int>(wait * 1000.0) : 0);
    if (ready > 0 && (pfd.revents & POLLIN)) {
      char buf[1024];
      sockaddr_in src{};
      socklen_t len = sizeof(src);
      const ssize_t n = recvfrom(
        sock, buf, sizeof(buf) - 1, 0, reinterpret_cast<sockaddr *>(&src), &len);
      if (n > 0) {
        char ip[INET_ADDRSTRLEN] = {0};
        inet_ntop(AF_INET, &src.sin_addr, ip, sizeof(ip));
        const auto reply = core.on_datagram(ip, std::string(buf, static_cast<std::size_t>(n)));
        if (reply) {
          sendto(
            sock, reply->data(), reply->size(), 0, reinterpret_cast<sockaddr *>(&src), len);
          std::fprintf(stderr, "l1w_pile_bridge: %s -> %s\n", ip, reply->c_str());
        }
      }
    }
    const double now = now_s();
    if (fake != nullptr) {
      fake->set_time(now);
    }
    if (const auto state = core.due(now)) {
      pile->send(*state);
    }
    if (now >= next_state) {
      core.update_pile(pile->connected(), pile->poll());
      const std::string msg = core.state_message();
      sendto(
        sock, msg.data(), msg.size(), 0, reinterpret_cast<sockaddr *>(&driver), sizeof(driver));
      next_state += period;
      if (next_state < now) {
        next_state = now + period;
      }
    }
  }
  close(sock);
  std::fprintf(stderr, "l1w_pile_bridge: stopped\n");
  return 0;
}
