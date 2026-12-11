#pragma once

#include "robot_types.h"
#include "FRTcpClient.h"
#include <mutex>
#include <memory>
#include <atomic>
#include <thread>
#include <array>
#include <chrono>
#include <cstdint>

#ifdef WINDOWS_OPTION
#define FR_LIB_CNDE_EXPORT __declspec(dllexport)
#else
#define FR_LIB_CNDE_EXPORT
#endif

class FR_LIB_CNDE_EXPORT FRCNDEClient
{
public:
	FRCNDEClient(std::shared_ptr<ROBOT_STATE_PKG> pkg, int* comErr);
	~FRCNDEClient();

	int Connect(std::string IP, int port);
	int SetReConnectParam(bool enable, int reconnectTime, int period);
	bool GetReConnectEnable();
	bool GetReConnState();
	int Close();
    int CopyState(ROBOT_STATE_PKG * state);

	int SendCNDEOutputConfig();
	int SetCNDEStart();
	int SetCNDEStop();

	int SetCNDEStateConfig(std::vector<RobotState> states, int period);
	int AddCNDEState(RobotState state);
	int DeleteCNDEState(RobotState state);
	int SetCNDEStatePeriod(int period);
	int GetCNDEStateConfig(std::vector<RobotState>& states, int& period);



	int GetConfigTypeSize(std::string typeStr);
	int GetSingleConfigTypeSize(std::string typeStr);

private:
	void RecvRobotStateThread();
	void InitAllStates();



private:

	std::atomic<bool> robotStateRunFlag{false};
    std::thread stateThread_;
    std::mutex snapshotMutex_;
    // Authoritative control snapshot; legacy SDK workers may clear robotStatePkg.
    ROBOT_STATE_PKG publishedState_{};
    // Driver compatibility: a source-progress sequence, separate from raw CNDE count.
    std::array<std::int32_t, 7> lastSourceTime_{};
    std::chrono::steady_clock::time_point sourceAdvancedAt_{};
    std::uint8_t sourceSequence_ = 0;
    bool sourceTimeSeen_ = false;
    bool sourceTimeFault_ = false;
    bool snapshotAvailable_ = false;
	std::shared_ptr <FRTcpClient> rtClient;
	std::shared_ptr<ROBOT_STATE_PKG> robotStatePkg;

	int robotStatePeriod = 8;
	uint8_t sendCount = 0;
	int* sockComErr = nullptr;

	std::mutex recvCNDEPkgMutex;

	std::map<RobotState, std::tuple<std::string, int, std::string, std::string>> allStates;  //
//           枚举键                 cnde状态名称 结构体索引  结构体中的数据类型  cnde中的数据类型

	std::vector<RobotState> configStates;
};
