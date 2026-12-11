#include "FRUdpClient.h"
#include "robot_error.h"
#include <arpa/inet.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>
#include <array>
#include <charconv>
#include <string_view>

namespace {
bool number(std::string_view text, int & value)
{
    const auto result = std::from_chars(text.data(), text.data() + text.size(), value);
    return !text.empty() && result.ec == std::errc{} && result.ptr == text.data() + text.size();
}
bool unpack(std::string_view wire, int & count, int & command, std::string_view & body)
{
    std::array<std::string_view, 6> fields;
    for (size_t i = 0; i < 5; ++i) {
        const auto end = wire.find("III");
        if (end == std::string_view::npos) return false;
        fields[i] = wire.substr(0, end);
        wire.remove_prefix(end + 3);
    }
    fields[5] = wire;
    int length = -1;
    if (fields[0] != "/f/b" || fields[5] != "/b/f" ||
        !number(fields[1], count) || !number(fields[2], command) ||
        !number(fields[3], length) || length <= 0 ||
        static_cast<size_t>(length) != fields[4].size()) return false;
    body = fields[4];
    return true;
}
}
FRUdpClient::~FRUdpClient() {Close();}
int FRUdpClient::Connect(std::string ip, int port)
{
    Close();
    std::lock_guard<std::mutex> call(call_mutex_);
    sockaddr_in peer{};
    peer.sin_family = AF_INET;
    peer.sin_port = htons(port);
    if (inet_pton(AF_INET, ip.c_str(), &peer.sin_addr) != 1) return ERR_PARAM_VALUE;
    fd_ = socket(AF_INET, SOCK_DGRAM | SOCK_CLOEXEC | SOCK_NONBLOCK, IPPROTO_UDP);
    if (fd_ < 0) return ERR_SOCKET_COM_FAILED;
    // UDP connect sets the peer/filter; it performs no TCP handshake.
    if (connect(fd_, reinterpret_cast<sockaddr *>(&peer), sizeof(peer)) != 0) {
        close(fd_); fd_ = -1; return ERR_SOCKET_COM_FAILED;
    }
    running_.store(true);
    receiver_ = std::thread(&FRUdpClient::RobotUDPCmdRecvThread, this);
    return 0;
}
int FRUdpClient::Close()
{
    std::lock_guard<std::mutex> call(call_mutex_);
    running_.store(false);
    if (receiver_.joinable()) receiver_.join();
    if (fd_ >= 0) {close(fd_); fd_ = -1;}
    return 0;
}
int FRUdpClient::SetUDPCmdRpyCallback(Callback callback)
{
    if (!callback) return ERR_PARAM_VALUE;
    callback_.store(callback);
    return 0;
}
int FRUdpClient::sendRaw(const std::string & frame)
{
    if (!running_.load() || fd_ < 0) return ERR_SOCKET_COM_FAILED;
    return send(fd_, frame.data(), frame.size(), MSG_DONTWAIT | MSG_NOSIGNAL) ==
           static_cast<ssize_t>(frame.size()) ? 0 : ERR_SOCKET_SEND_FAILED;
}
int FRUdpClient::SendFrame(std::string frame)
{
    std::lock_guard<std::mutex> call(call_mutex_);
    return sendRaw(frame);
}
int FRUdpClient::SendFrameAndWait(const std::string & frame, int timeoutMs)
{
    std::lock_guard<std::mutex> call(call_mutex_);
    int count = -1, command = -1;
    std::string_view body;
    if (timeoutMs <= 0 || !unpack(frame, count, command, body)) return ERR_PARAM_VALUE;
    std::unique_lock<std::mutex> lock(reply_mutex_);
    count_ = count; command_ = command; pending_ = true; received_ = false;
    deadline_ = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeoutMs);
    const int sent = sendRaw(frame);
    if (sent != 0) {pending_ = false; return sent;}
    const bool replied = reply_ready_.wait_until(lock, deadline_, [this]() {return received_;});
    pending_ = false;
    if (!replied) return ERR_SOCKET_RECV_FAILED;
    // Keep transport receipt separate from controller command acceptance.
    // The vendor callback supplies raw content, with no published mapping for
    // 689/690/376. In particular neither "0" nor "1" is verified success.
    // Raw content remains available through the vendor reply callback. Never
    // synchronously log here: a full stderr pipe can violate the wait bound.
    return ERR_MF_UDP_REPLY_UNVERIFIED;
}
void FRUdpClient::RobotUDPCmdRecvThread()
{
    while (running_.load()) {
        pollfd descriptor{fd_, POLLIN, 0};
        if (poll(&descriptor, 1, 20) <= 0) continue;
        char buffer[2048];
        const auto size = recv(fd_, buffer, sizeof(buffer), MSG_DONTWAIT | MSG_TRUNC);
        if (size <= 0 || static_cast<size_t>(size) > sizeof(buffer)) continue;
        int count = -1, command = -1;
        std::string_view body;
        if (!unpack(std::string_view(buffer, size), count, command, body)) continue;
        {
            std::lock_guard<std::mutex> lock(reply_mutex_);
            if (pending_ && !received_ && count == count_ && command == command_ &&
                std::chrono::steady_clock::now() <= deadline_) {
                received_ = true;
                reply_ready_.notify_one();
            }
        }
        const auto callback = callback_.load();
        if (callback) {
            try {callback(1, count, command, body.size(), std::string(body));}
            catch (...) {callback_.store(nullptr);}
        }
    }
}
