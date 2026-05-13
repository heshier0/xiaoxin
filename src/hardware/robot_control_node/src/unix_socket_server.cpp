#include "unix_socket_server.hpp"
#include <unistd.h>
#include <cstring>
#include <cstdio>
#include <sys/select.h>
#include <errno.h>

namespace unix_socket {

UnixSocketServer::UnixSocketServer(const std::string& socket_path, DataHandler handler)
    : socket_path_(socket_path), data_handler_(std::move(handler)) {
    
    // 创建Unix domain socket (UDP模式)
    server_fd_ = ::socket(AF_UNIX, SOCK_DGRAM, 0);
    if (server_fd_ < 0) {
        std::perror("Failed to create Unix socket (DGRAM)");
        return;
    }

    // 删除已存在的socket文件
    ::unlink(socket_path_.c_str());

    // 绑定socket地址
    struct sockaddr_un server_addr{};
    server_addr.sun_family = AF_UNIX;
    std::strncpy(server_addr.sun_path, socket_path_.c_str(), sizeof(server_addr.sun_path) - 1);

    if (::bind(server_fd_, reinterpret_cast<struct sockaddr*>(&server_addr), sizeof(server_addr)) < 0) {
        std::perror("UnixSocketServer bind failed");
        closeSocket();
        return;
    }

    std::printf("UnixSocketServer created (UDP mode): %s\n", socket_path_.c_str());
}

UnixSocketServer::~UnixSocketServer() {
    stop();
    ::unlink(socket_path_.c_str());
}

void UnixSocketServer::closeSocket() noexcept {
    if (server_fd_ >= 0) {
        ::close(server_fd_);
        server_fd_ = -1;
    }
}

void UnixSocketServer::start() {
    if (server_fd_ < 0 || running_.load()) {
        std::perror("UnixSocketServer start failed: invalid socket or already running");
        return;
    }
    running_.store(true);
    worker_ = std::thread(&UnixSocketServer::run, this);
}

void UnixSocketServer::stop() {
    if (!running_.load()) {
        return;
    }
    running_.store(false);

    // 关闭socket，使accept/recv从阻塞中返回
    closeSocket();

    // 等待工作线程退出
    std::printf("Waiting for UnixSocketServer thread to exit...\n");
    if (worker_.joinable()) {
        worker_.join();
    }
}

bool UnixSocketServer::send(const sockaddr_un& client_addr, const uint8_t* data, std::size_t len) const {
    if (server_fd_ < 0 || data == nullptr || len == 0) {
        return false;
    }

    ssize_t sent_bytes = ::sendto(server_fd_, data, len, 0,
                                  reinterpret_cast<const struct sockaddr*>(&client_addr),
                                  sizeof(client_addr));
    if (sent_bytes < 0) {
        std::perror("UnixSocketServer sendto failed");
        return false;
    }

    return true;
}

void UnixSocketServer::setDataHandler(DataHandler handler) {
    data_handler_ = std::move(handler);
}

void UnixSocketServer::run() {
    std::vector<uint8_t> buffer(4096);

    while (running_.load()) {
        fd_set readfds;
        FD_ZERO(&readfds);
        FD_SET(server_fd_, &readfds);

        struct timeval timeout;
        timeout.tv_sec = 1;  // 1 second timeout
        timeout.tv_usec = 0;

        int ret = select(server_fd_ + 1, &readfds, nullptr, nullptr, &timeout);
        if (ret < 0) {
            if (!running_.load()) {
                break;
            }
            std::perror("UnixSocketServer select failed");
            continue;
        } else if (ret == 0) {
            // Timeout, continue loop
            continue;
        }

        if (FD_ISSET(server_fd_, &readfds)) {
            // 接收数据报（UDP模式）
            struct sockaddr_un client_addr{};
            socklen_t client_len = sizeof(client_addr);
            
            ssize_t recv_bytes = ::recvfrom(server_fd_, buffer.data(), buffer.size(), 0,
                                            reinterpret_cast<struct sockaddr*>(&client_addr),
                                            &client_len);
            
            if (recv_bytes > 0) {
                std::printf("UnixSocketServer: Received %zd bytes from client\n", recv_bytes);
                std::vector<uint8_t> data(buffer.begin(), buffer.begin() + recv_bytes);
                
                if (data_handler_) {
                    data_handler_(data, client_addr);
                }
            } else if (recv_bytes < 0) {
                if (!running_.load()) {
                    break;
                }
                std::perror("UnixSocketServer recvfrom failed");
            }
        }
    }
}

}
