#ifndef BE566F63_A6D9_4178_B516_66EED8F40474
#define BE566F63_A6D9_4178_B516_66EED8F40474

#include <string>
#include <functional>
#include <thread>
#include <atomic>
#include <vector>
#include <cstdint>
#include <sys/socket.h>
#include <sys/un.h>

namespace unix_socket {

class UnixSocketServer {
public:
    using DataHandler = std::function<void(const std::vector<uint8_t>&, const sockaddr_un&)>;

    explicit UnixSocketServer(const std::string& socket_path, DataHandler handler = nullptr);
    ~UnixSocketServer();

    UnixSocketServer(const UnixSocketServer&) = delete;
    UnixSocketServer& operator=(const UnixSocketServer&) = delete;
    UnixSocketServer(UnixSocketServer&&) = delete;
    UnixSocketServer& operator=(UnixSocketServer&&) = delete;

    void start();
    void stop();
    
    bool isValid() const noexcept { return server_fd_ >= 0; }
    bool send(const sockaddr_un& client_addr, const uint8_t* data, std::size_t len) const;
    bool send(const sockaddr_un& client_addr, const std::vector<uint8_t>& data) const {
        return send(client_addr, data.data(), data.size());
    }

    void setDataHandler(DataHandler handler);
    std::string getSocketPath() const { return socket_path_; }

private:
    void run();
    void closeSocket() noexcept;

    int server_fd_{-1};
    std::string socket_path_;
    DataHandler data_handler_{nullptr};
    
    std::thread worker_;
    std::atomic_bool running_{false};
};

}


#endif /* BE566F63_A6D9_4178_B516_66EED8F40474 */
