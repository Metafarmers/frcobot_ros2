// Copyright 2026 Metafarmers
// SPDX-License-Identifier: BSD-3-Clause
#include "robot.h"
#include <chrono>
#include <iostream>
#include <string>
#include <thread>
#include <mutex>
#include <vector>

namespace
{
struct Reply
{
  int count;
  int command;
  std::string body;
};
std::mutex reply_mutex;
std::vector<Reply> replies;

void captureReply(int, int count, int command, int, std::string content)
{
  std::lock_guard<std::mutex> lock(reply_mutex);
  replies.push_back({count, command, content});
}
}  // namespace

int main(int argc, char ** argv)
{
  if (argc != 2) {return 2;}
  const bool normal = std::string(argv[1]) == "normal";
  const bool state_only = std::string(argv[1]).rfind("state_", 0) == 0;
  FRRobot robot;
  if (std::string(argv[1]) == "state_constant_count_no_reconnect") {
    robot.SetReConnectParam(false, 1000, 50);
  }
  if (std::string(argv[1]) == "state_no_clock") {
    robot.SetRobotRealtimeStateConfig({RobotState::RobotState, RobotState::JointCurPos}, 8);
  } else {
    robot.SetRobotRealtimeStateConfig(
      {RobotState::RobotState, RobotState::JointCurPos, RobotState::RobotTime}, 8);
  }
  const int connected = robot.RPC("127.31.92.3");
  std::cout << "RPC {\"rc\":" << connected << "}" << std::endl;
  if (connected != 0) {return 3;}
  robot.SetCmdRpyCallback(captureReply);
  const auto state = [&]() {
      ROBOT_STATE_PKG packet{};
      const int rc = robot.GetRobotRealTimeState(&packet);
      std::cout << "STATE {\"rc\":" << rc << ",\"frame\":" <<
        static_cast<int>(packet.frame_cnt) << ",\"joint\":" << packet.jt_cur_pos[0] << "}" <<
        std::endl;
    };
  state();
  if (state_only) {
    for (int i = 0; i < 20; ++i) {
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
      state();
    }
    robot.CloseRPC();
    return 0;
  }
  const auto call = [](const char * name, int index, auto function) {
      const auto start = std::chrono::steady_clock::now();
      const int rc = function();
      const double ms = std::chrono::duration<double, std::milli>(
        std::chrono::steady_clock::now() - start).count();
      std::cout << "PROBE {\"method\":\"" << name << "\",\"index\":" << index <<
        ",\"rc\":" << rc << ",\"ms\":" << ms << "}" << std::endl;
      return rc;
    };
  call("start", -1, [&]() {return robot.ServoMoveStart(1);});
  ExaxisPos axis{};
  for (int i = 0; i < (normal ? 300 : 3); ++i) {
    JointPos joint{};
    joint.jPos[0] = i * 0.001;
    call("servo", i, [&]() {return robot.ServoJ(&joint, &axis, 0, 0, 0.02F, 0, 0, i, 1);});
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  call("end", -1, [&]() {return robot.ServoMoveEnd(1);});
  state();
  robot.CloseRPC();
  // Receiver is joined. Print outside the deadline-sensitive transport path.
  for (const auto & reply : replies) {
    std::string hex;
    constexpr char digits[] = "0123456789abcdef";
    for (unsigned char byte : reply.body) {
      hex += digits[byte >> 4];
      hex += digits[byte & 15];
    }
    std::cout << "REPLY {\"count\":" << reply.count << ",\"command\":" <<
      reply.command << ",\"body_hex\":\"" << hex << "\"}" << std::endl;
  }
  return 0;
}
