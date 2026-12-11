// MF Linux adapter for the upstream UDP command protocol.
#pragma once
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <mutex>
#include <string>
#include <thread>

class FRUdpClient
{
public:
    using Callback = void (*)(int, int, int, int, std::string);
    FRUdpClient() = default;
    ~FRUdpClient();
    int Connect(std::string ip, int port);
    int Close();
    int SetUDPCmdRpyCallback(Callback callback);
    int SendFrame(std::string frame);
    // One send and bounded matching reply wait; never retransmits. Raw response
    // content is NOT an XML-RPC errno. Until a method's response contract is
    // verified, receipt returns ERR_MF_UDP_REPLY_UNVERIFIED, never success.
    int SendFrameAndWait(const std::string & frame, int timeoutMs);
private:
    void RobotUDPCmdRecvThread();
    int sendRaw(const std::string & frame);
    int fd_ = -1;
    std::atomic<bool> running_{false};
    std::thread receiver_;
    std::atomic<Callback> callback_{nullptr};
    std::mutex call_mutex_;
    std::mutex reply_mutex_;
    std::condition_variable reply_ready_;
    bool pending_ = false;
    bool received_ = false;
    int count_ = -1;
    int command_ = -1;
    std::chrono::steady_clock::time_point deadline_{};
};
