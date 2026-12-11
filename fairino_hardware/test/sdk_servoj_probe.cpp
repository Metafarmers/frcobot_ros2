// Copyright 2026 Metafarmers
// SPDX-License-Identifier: BSD-3-Clause
#include "robot.h"
#include "XmlRpcClient.h"
#include "XmlRpcValue.h"
#include <atomic>
#include <cerrno>
#include <sys/select.h>
#include <chrono>
#include <dlfcn.h>
#include <iomanip>
#include <iostream>
#include <string>
#include <thread>

// This test executable intentionally has no configurable robot endpoint.
constexpr const char * kLoopback = "127.31.92.3";

namespace
{
std::atomic<bool> delaySelectOnce{false};
class SlowRequestClient : public XmlRpc::XmlRpcClient
{
public:
  explicit SlowRequestClient(bool delay)
  : XmlRpcClient(kLoopback, 20003), delay_(delay) {}

protected:
  bool generateRequest(const char * method, const XmlRpc::XmlRpcValue & params) override
  {
    const bool result = XmlRpcClient::generateRequest(method, params);
    if (delay_) {std::this_thread::sleep_for(std::chrono::milliseconds(100));}
    return result;
  }

private:
  bool delay_;
};
int expiredProbe(const std::string & mode)
{
  SlowRequestClient client(mode == "expired_before_send");
  XmlRpc::XmlRpcValue params, result;
  for (int i = 0; i < 6; ++i) {
    params[0][i] = 0.0;
  }
  for (int i = 0; i < 4; ++i) {
    params[1][i] = 0.0;
  }
  params[2] = params[3] = params[5] = params[6] = 0.0;
  params[4] = 0.02;
  params[7] = 0;
  delaySelectOnce.store(mode == "expired_after_wait");
  const auto began = std::chrono::steady_clock::now();
  const bool received = client.executeOnce("ServoJ", params, result, 0.060);
  delaySelectOnce.store(false);
  const double ms = std::chrono::duration<double, std::milli>(
    std::chrono::steady_clock::now() - began).count();
  client.close();
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  std::cout << "PROBE {\"kind\":\"Expired\",\"received\":" << received
            << ",\"elapsed_ms\":" << ms << "}" << std::endl;
  return 0;
}
}  // namespace

// Test-only scheduler pause after readiness is reported by the real select().
// The probe endpoint remains fixed loopback; normal cases just forward select.
extern "C" int select(
  int nfds, fd_set * reads, fd_set * writes, fd_set * errors,
  struct timeval * timeout)
{
  static const auto realSelect = reinterpret_cast<decltype(& ::select)>(
    dlsym(RTLD_NEXT, "select"));
  if (!realSelect) {errno = ENOSYS; return -1;}
  const int ready = realSelect(nfds, reads, writes, errors, timeout);
  if (delaySelectOnce.exchange(false)) {
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
  }
  return ready;
}
int main(int argc, char ** argv)
{
  if (argc != 2) {return 2;}
  const std::string mode(argv[1]);
  if (mode == "expired_before_send" || mode == "expired_after_wait") {
    return expiredProbe(mode);
  }
  const int count = std::stoi(argv[1]);
  if (count < 1 || count > 1000) {return 2;}
  Dl_info info{};
  dladdr(dlsym(RTLD_DEFAULT, "_ZN7FRRobot3RPCEPKc"), &info);
  std::cout << "PROBE {\"kind\":\"library\",\"path\":\""
            << (info.dli_fname ? info.dli_fname : "unknown") << "\"}" << std::endl;
  FRRobot robot;
  robot.SetRobotRealtimeStateConfig(
    {RobotState::RobotState, RobotState::JointCurPos, RobotState::RobotTime}, 8);
  const int init = robot.RPC(kLoopback);
  std::cout << "PROBE {\"kind\":\"RPC\",\"rc\":" << init << "}" << std::endl;
  if (init) {return 3;}
  for (int i = 0; i < count; ++i) {
    JointPos target{};
    ExaxisPos external{};
    target.jPos[0] = i * 0.001;
    const auto start = std::chrono::steady_clock::now();
    const int rc = robot.ServoJ(&target, &external, 0, 0, 0.02f, 0, 0, i, 0);
    const auto ms = std::chrono::duration<double, std::milli>(
      std::chrono::steady_clock::now() - start).count();
    std::cout << "PROBE {\"kind\":\"ServoJ\",\"index\":" << i
              << ",\"rc\":" << rc << ",\"elapsed_ms\":" << ms << "}" << std::endl;
    std::this_thread::sleep_until(start + std::chrono::milliseconds(20));
  }
  const int closed = robot.CloseRPC();
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  const double alive_until = std::chrono::duration<double>(
    std::chrono::steady_clock::now().time_since_epoch()).count();
  std::cout << "PROBE {\"kind\":\"CloseRPC\",\"rc\":" << closed
            << ",\"alive_until\":" << std::fixed << std::setprecision(9)
            << alive_until << "}" << std::endl;
  return closed;
}
