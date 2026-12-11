// Copyright 2026 Metafarmers
// SPDX-License-Identifier: BSD-3-Clause
#include "FRCNDEClient.h"
#include <chrono>
#include <iostream>
#include <sstream>
#include <thread>

int main()
{
  auto raw = std::make_shared<ROBOT_STATE_PKG>();
  int communication_error = 0;
  FRCNDEClient client(raw, &communication_error);
  client.SetCNDEStateConfig(
    {RobotState::RobotState, RobotState::JointCurPos,
      RobotState::RobotTime, RobotState::MainCode, RobotState::SafetyStop0State}, 8);
  const auto connect = [&]() {
      std::cout << "RESULT {\"connected\":" << client.Connect("127.31.92.4", 20005)
                << "}" << std::endl;
    };
  connect();
  std::string line;
  while (std::getline(std::cin, line)) {
    std::istringstream command(line);
    std::string operation;
    command >> operation;
    if (operation == "close") {break;}
    if (operation == "connect") {
      client.Close();
      connect();
      continue;
    }
    if (operation == "mutate") {
      // The fixture has paused after the last complete frame. This models the
      // SDK command worker clearing its legacy cache, without racing the writer.
      *raw = ROBOT_STATE_PKG{};
    }
    int expected = 0;
    double expected_joint = 0.0;
    command >> expected >> expected_joint;
    ROBOT_STATE_PKG state{};
    int rc = -1;
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(500);
    bool matched = false;
    do {
      rc = client.CopyState(&state);
      matched = operation == "wait" ?
        rc == 0 && state.frame_cnt == expected && state.jt_cur_pos[0] == expected_joint :
        operation == "error" ? rc == expected :
        operation == "fault" ? rc == 0 && state.main_code == expected : true;
      if (matched) {break;}
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    } while (std::chrono::steady_clock::now() < deadline);
    std::cout << "RESULT {\"rc\":" << rc << ",\"frame\":" <<
      static_cast<int>(state.frame_cnt) << ",\"joint\":" << state.jt_cur_pos[0] <<
      ",\"main\":" << state.main_code << ",\"safety\":" <<
      static_cast<int>(state.safety_stop0_state) << ",\"matched\":" <<
      (matched ? "true" : "false") << "}" << std::endl;
  }
  client.Close();
  return 0;
}
