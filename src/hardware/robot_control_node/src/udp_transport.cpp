#include "udp_transport.hpp"
#include <iostream>
#include <cstring>
#include <stdexcept>
#include <cerrno>
#include <exception>
#include <sstream>
#include <iomanip>
#include <sys/stat.h>
#include <sys/types.h>

#include <sys/select.h>
#include <fcntl.h>
#include <sys/socket.h>
#include <arpa/inet.h>
#include <unistd.h>


namespace udp {
    std::atomic<uint16_t> UdpTransport::frame_index_{0};
    UdpTransport::UdpTransport(const std::string& local_ip, uint16_t local_port,
                           const std::string& remote_ip, uint16_t remote_port,
                           bool enable_tx_log,
                           bool enable_rx_log)
                        : sockfd_(-1),
                        remote_addr_(),
                        tx_log_enabled_(enable_tx_log),
                        rx_log_enabled_(enable_rx_log) {

        std::cout << "[UdpTransport] Creating socket: local=" << local_ip << ":" << local_port 
                  << ", remote=" << remote_ip << ":" << remote_port << std::endl;
        
        if (tx_log_enabled_) {
            init_tx_log();
        }
        if (rx_log_enabled_) {
            init_rx_log();
        }

        // create socket
        sockfd_ = socket(AF_INET, SOCK_DGRAM, 0);
        if (sockfd_ < 0) {
            throw std::runtime_error("Failed to create socket");
        }

        int opt = 1;
        if (::setsockopt(sockfd_, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt)) < 0) {
            std::perror("UdpComm setsockopt SO_REUSEADDR failed");
        }

        // non-blocking mode (optional)
        //int flags = fcntl(sockfd_, F_GETFL, 0);
        //::fcntl(sockfd_, F_SETFL, flags | O_NONBLOCK);

        struct sockaddr_in local_addr;
        std::memset(&local_addr, 0, sizeof(local_addr));
        local_addr.sin_family = AF_INET;   
        local_addr.sin_port = htons(local_port);
        if (::inet_pton(AF_INET, local_ip.c_str(), &local_addr.sin_addr) <= 0) {
            closeSocket();
            throw std::runtime_error("[UdpTransport]:local address inet_pton failed");
        }

        if (::bind(sockfd_, reinterpret_cast<struct sockaddr*>(&local_addr), sizeof(local_addr)) < 0) {
            // std::perror("UdpTransport bind failed");
            closeSocket();
            throw std::runtime_error("[UdpTransport]: bind local address failed");
        }

        std::memset(&remote_addr_, 0, sizeof(struct sockaddr_in));
        remote_addr_.sin_family = AF_INET;
        remote_addr_.sin_port = htons(remote_port);
        if (::inet_pton(AF_INET, remote_ip.c_str(), &remote_addr_.sin_addr) <= 0) {
            std::perror("UdpTransport inet_pton target_ip failed");
            closeSocket();
            throw std::runtime_error("[UdpTransport]: remote address inet_pton failed");
        }
    
        running_ = true;
        recv_thread_ = std::thread(&UdpTransport::recv_loop, this);

    }   


    UdpTransport::~UdpTransport()
    {
        running_ = false;
        closeSocket();

        if (recv_thread_.joinable()) {
            recv_thread_.join();
        }
        
        // 关闭发送日志线程和文件
        if (tx_log_enabled_) {
            tx_log_running_ = false;
            tx_log_cv_.notify_all();
            if (tx_log_thread_.joinable()) {
                tx_log_thread_.join();
            }
            // 确保剩余数据写入
            if (!tx_log_buffer_.empty()) {
                flush_tx_log_buffer();
            }
            if (tx_log_file_.is_open()) {
                tx_log_file_.close();
            }
        }
        
        // 关闭接收日志线程和文件
        if (rx_log_enabled_) {
            rx_log_running_ = false;
            rx_log_cv_.notify_all();
            if (rx_log_thread_.joinable()) {
                rx_log_thread_.join();
            }
            // 确保剩余数据写入
            if (!rx_log_buffer_.empty()) {
                flush_rx_log_buffer();
            }
            if (rx_log_file_.is_open()) {
                rx_log_file_.close();
            }
        }

    }

    void UdpTransport::closeSocket()
    {
        if (sockfd_ >= 0) {
            ::close(sockfd_);
            sockfd_ = -1;
        }
    }


    bool UdpTransport::send_data(const std::vector<uint8_t>& data)
    {
        if (sockfd_ < 0) {
            return false;
        }
   
        ssize_t sent = ::sendto(
            sockfd_,
            data.data(),
            data.size(),
            0,
            reinterpret_cast<sockaddr*>(&remote_addr_),
            sizeof(remote_addr_)
        );

        if (sent < 0) {
            std::perror("UdpTransport::send failed");
            return false;
        }

        return static_cast<size_t>(sent) == data.size();
    }

    bool UdpTransport::wait_and_pop(std::vector<uint8_t>& out, int timeout_ms) {
        auto result = rx_queue_.pop(timeout_ms);
        if (!result) {
            return false; // 超时
        }
        out = std::move(*result);
        return true;
    }

    void UdpTransport::recv_loop() {
        constexpr size_t MAX_UDP_PACKET_SIZE = 512; // accommodate typical MTU without truncation
        std::vector<uint8_t> buffer(MAX_UDP_PACKET_SIZE);
        
        std::cout << "[UdpTransport] Starting recv_loop" << std::endl;

        while (running_) {
            if (sockfd_ < 0) {
                break;
            }

            fd_set readfds;
            FD_ZERO(&readfds);
            FD_SET(sockfd_, &readfds);
            struct timeval tv;
            tv.tv_sec = 0;
            tv.tv_usec = 200 * 1000; // 200ms timeout to re-check running_
            int ready = ::select(sockfd_ + 1, &readfds, nullptr, nullptr, &tv);
            if (ready < 0) {
                if (!running_) {
                    break;
                }
                if (errno == EBADF) {
                    std::perror("UdpTransport::recv_loop: bad socket fd, exiting recv loop");
                    break;
                }
                if (errno == EINTR) {
                    continue;
                }
                std::perror("UdpTransport::recv_loop: select failed");
                continue;
            } else if (ready == 0) {
                continue; // timeout, loop and check running_
            }

            struct sockaddr_in from_addr{};
            socklen_t from_len = sizeof(from_addr);
            ssize_t n = ::recvfrom(sockfd_, buffer.data(), buffer.size(), 0,
                        reinterpret_cast<sockaddr*>(&from_addr), &from_len);
            if (n < 0) {
                if (!running_) { 
                    std::cout << "[UdpTransport] recv_loop stopping" << std::endl;
                    break;
                }
                if (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR) {
                    continue;
                }
                std::perror("UdpTransport::recv_loop: recvfrom failed");
                continue;
            }
            if (n == static_cast<ssize_t>(buffer.size())) {
                std::cerr << "[UdpTransport] Warning: received packet may be truncated (>= buffer size)" << std::endl;
            }
            
            // log the source address of the received packet
            char ip_str[INET_ADDRSTRLEN];
            inet_ntop(AF_INET, &from_addr.sin_addr, ip_str, INET_ADDRSTRLEN);
            // std::cout << "[UdpTransport] Received " << n << " bytes from " 
                    //   << ip_str << ":" << ntohs(from_addr.sin_port) << std::endl;
            // print_hex(buffer.data(), n);

            std::vector<uint8_t> packet(buffer.begin(), buffer.begin() + n);
            
            // 记录接收日志（异步入队，不阻塞）
            if (rx_log_enabled_) {
                enqueue_rx_log(packet, ip_str, ntohs(from_addr.sin_port));
            }
            
            rx_queue_.push(std::move(packet)); // 使用线程安全队列的 push 方法
        }
        std::cout << "[UdpTransport] Recv thread exited" << std::endl;
    }

    uint8_t UdpTransport::checksum8(uint8_t channel, uint16_t serial, const uint8_t* data, size_t len) {
        uint8_t sum = channel;
        sum += static_cast<uint8_t>(serial & 0xFF);
        sum += static_cast<uint8_t>((serial >> 8) & 0xFF);
        for (size_t i = 0; i < len; ++i) {
            sum += data[i];
        }
        return static_cast<uint8_t>(sum);
    }

    void UdpTransport::pack_udp_frame(uint8_t channel, 
                                     const uint8_t* payload, 
                                     size_t payload_len, 
                                     frame_t& out_frame) {
        if (!payload || payload_len == 0) {
            std::perror("UdpTransport::pack_udp_frame: empty payload");
            out_frame.len = 0;
            out_frame.buf = nullptr;
            return;
        }

        out_frame.len = 1 + 2 + payload_len + 1;
        out_frame.buf = std::make_unique<uint8_t[]>(out_frame.len);
        // out_frame.serial = serial;
        out_frame.buf[0] = channel;
        
        // 使用原子操作获取和递增 frame_index_
        uint16_t current_index = frame_index_.fetch_add(1, std::memory_order_relaxed);
        out_frame.buf[1] = static_cast<uint8_t>(current_index & 0xFF);
        out_frame.buf[2] = static_cast<uint8_t>((current_index >> 8) & 0xFF);
        std::memcpy(out_frame.buf.get() + 3, payload, payload_len);
        out_frame.buf[1 + 2 + payload_len] = checksum8(channel, current_index, payload, payload_len);

        return;
    }

    void UdpTransport::send_udp_frame(udp::frame_t& frame, int retries) {
        if (is_valid() == false) {
            std::printf("UdpTransport send udp frame: socket is not valid\n");
            return;
        }

        if (!frame.buf || frame.len == 0) {
            std::printf("UdpTransport send udp frame: frame buffer is null\n");
            return;
        }

        // uint16_t reg_addr = 0;
        // if (try_extract_modbus_read_reg(frame, reg_addr)) {
        //     remember_pending_read(frame.serial, reg_addr);
        // }

        std::vector<uint8_t> data(frame.buf.get(), frame.buf.get() + frame.len);

        // 记录发送日志（异步入队，不阻塞）
        if (tx_log_enabled_) {
            enqueue_tx_log(data);
        }

        // ::usleep(15000); 
        std::this_thread::sleep_for(std::chrono::milliseconds(4)); // small delay to avoid sending bursts too quickly

        std::lock_guard<std::mutex> lock(send_mutex_); // 添加发送锁
        for (int attempt = 0; attempt < retries; ++attempt) {
            bool success = send_data(data);
            if (success) {
               // std::cout << "Successfully sent "  << frame.len << " bytes to STM32 via UDP." << std::endl;
                return;
            }

            std::perror("[UdpTransport] send_udp_frame: send failed, retrying...");
            if (attempt == retries - 1) {
                std::printf("[UdpTransport] send_udp_frame: all %d attempts failed.\n", retries);
                ::sleep(1);
            }   
        }

    }

    int UdpTransport::parse_udp_frame_to_modbus_frame(const frame_t* in_frame, ModbusFrame* out_frame) {
        if (!in_frame || in_frame->len < 4 || !in_frame->buf) {
            std::perror("[UdpTransport]:Frame received from stm32 is error");
            return -1;
        }

        size_t total_len = in_frame->len;
        const uint8_t* buf_ptr = in_frame->buf.get();
        uint8_t channel = buf_ptr[0];
        uint16_t serial = (static_cast<uint16_t>(buf_ptr[1]) << 8) | static_cast<uint16_t>(buf_ptr[2]);

        // uint8_t checksum = buf_ptr[total_len - 1];
        // uint8_t calculated_checksum = checksum8(channel, serial, buf_ptr + 3, total_len - 4);
        // if (checksum != calculated_checksum) {
        //     std::fprintf(stderr, "Checksum mismatch: expected 0x%02X, got 0x%02X\n", calculated_checksum, checksum);
        //     return -1;
        // }

        out_frame->len = total_len - 4;  // remove channel(1) + serial(2) + checksum(1)
        out_frame->buf = std::make_unique<uint8_t[]>(out_frame->len);
        std::memcpy(out_frame->buf.get(), buf_ptr + 3, out_frame->len);

        return static_cast<int>(serial);
    }

    int UdpTransport::parse_udp_raw_to_modbus_frame(const uint8_t* data, size_t len, ModbusFrame* out_frame) {
        if (!data || len < 4) {
            std::perror("Raw data received from stm32 is error");
            return -1;
        }
        // std::printf("Recv:");
        // print_hex(data, len);

        udp::frame_t udp_frame;
        udp_frame.len = len;
        udp_frame.buf = std::make_unique<uint8_t[]>(len);
        std::memcpy(udp_frame.buf.get(), data, len);
        return parse_udp_frame_to_modbus_frame(&udp_frame, out_frame);
    }
    
    std::string UdpTransport::get_log_directory() const {
        const char* home = std::getenv("HOME");
        if (!home) {
            home = "/tmp";
        }
        return std::string(home) + "/ros_log";
    }
    
    std::string UdpTransport::get_timestamp() const {
        auto now = std::chrono::system_clock::now();
        auto time_t_now = std::chrono::system_clock::to_time_t(now);
        auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(
            now.time_since_epoch()) % 1000;
        
        std::stringstream ss;
        ss << std::put_time(std::localtime(&time_t_now), "%Y%m%d_%H%M%S");
        ss << '_' << std::setfill('0') << std::setw(3) << ms.count();
        return ss.str();
    }
    
    void UdpTransport::init_tx_log() {
        std::string log_dir = get_log_directory();
        
        // 创建日志目录
        struct stat st;
        if (stat(log_dir.c_str(), &st) != 0) {
            if (mkdir(log_dir.c_str(), 0755) != 0) {
                std::cerr << "[UdpTransport] Failed to create log directory: " << log_dir 
                          << ", error: " << strerror(errno) << std::endl;
                tx_log_enabled_ = false;
                return;
            }
        }
        
        // 生成日志文件名: udp_tx_YYYYMMDD_HHMMSS_mmm.log
        std::string log_file = log_dir + "/udp_tx_" + get_timestamp() + ".log";
        
        tx_log_file_.open(log_file, std::ios::out | std::ios::app);
        if (!tx_log_file_.is_open()) {
            std::cerr << "[UdpTransport] Failed to open log file: " << log_file << std::endl;
            tx_log_enabled_ = false;
            return;
        }
        
        // 写入日志头
        tx_log_file_ << "# UDP Tx Log Started at " << get_timestamp() << std::endl;
        tx_log_file_ << "# Format: [序号] [时间戳] [数据长度] [十六进制数据]" << std::endl;
        tx_log_file_ << "# 缓冲模式: 批量写入 (每" << LOG_BATCH_SIZE << "条或" 
                     << LOG_FLUSH_INTERVAL_MS << "ms)" << std::endl;
        tx_log_file_ << "# ================================================" << std::endl;
        tx_log_file_.flush();
        
        // 启动后台写入线程
        tx_log_running_ = true;
        tx_log_thread_ = std::thread(&UdpTransport::tx_log_writer_loop, this);
        
        std::cout << "[UdpTransport] Tx logging enabled (async batch mode): " << log_file << std::endl;
    }
    
    void UdpTransport::tx_log_writer_loop() {
        while (tx_log_running_) {
            std::unique_lock<std::mutex> lock(tx_log_mutex_);
            
            // 等待条件：缓冲区满或超时
            tx_log_cv_.wait_for(lock, std::chrono::milliseconds(LOG_FLUSH_INTERVAL_MS),
                [this] { 
                    return !tx_log_running_ || tx_log_buffer_.size() >= LOG_BATCH_SIZE; 
                });
            
            // 如果有数据，批量写入
            if (!tx_log_buffer_.empty()) {
                for (const auto& entry : tx_log_buffer_) {
                    tx_log_file_ << entry;
                }
                tx_log_file_.flush();
                tx_log_buffer_.clear();
            }
        }
    }
    
    void UdpTransport::enqueue_tx_log(const std::vector<uint8_t>& data) {
        std::string entry = format_tx_log_entry(data);
        
        {
            std::lock_guard<std::mutex> lock(tx_log_mutex_);
            tx_log_buffer_.push_back(std::move(entry));
            
            // 如果缓冲区达到阈值，通知写入线程
            if (tx_log_buffer_.size() >= LOG_BATCH_SIZE) {
                tx_log_cv_.notify_one();
            }
        }
    }
    
    void UdpTransport::flush_tx_log_buffer() {
        std::lock_guard<std::mutex> lock(tx_log_mutex_);
        if (!tx_log_buffer_.empty() && tx_log_file_.is_open()) {
            for (const auto& entry : tx_log_buffer_) {
                tx_log_file_ << entry;
            }
            tx_log_file_.flush();
            tx_log_buffer_.clear();
        }
    }
    
    std::string UdpTransport::format_tx_log_entry(const std::vector<uint8_t>& data) {
        std::stringstream ss;
        tx_log_count_++;
        
        // 格式: [序号] [时间戳] [长度] [十六进制数据]
        ss << "[" << tx_log_count_ << "] ";
        ss << get_timestamp() << " ";
        ss << data.size() << " ";
        
        // 写入十六进制数据
        ss << std::hex << std::setfill('0');
        for (size_t i = 0; i < data.size(); ++i) {
            ss << std::setw(2) << static_cast<int>(data[i]);
            if (i < data.size() - 1) {
                ss << " ";
            }
        }
        ss << std::dec;  // 恢复十进制
        
        // 添加人类可读的注释
        if (data.size() >= 4) {
            uint8_t channel = data[0];
            uint16_t serial = (static_cast<uint16_t>(data[2]) << 8) | data[1];
            ss << "  # channel=0x" << std::hex << std::setw(2) << static_cast<int>(channel) 
               << std::dec << " serial=" << serial;
        }
        
        ss << std::endl;
        return ss.str();
    }
    
    void UdpTransport::enable_tx_logging(bool enable) {
        if (enable == tx_log_enabled_) {
            return;
        }
        
        if (enable) {
            tx_log_enabled_ = true;
            init_tx_log();
        } else {
            tx_log_enabled_ = false;
            tx_log_running_ = false;
            tx_log_cv_.notify_all();
            
            if (tx_log_thread_.joinable()) {
                tx_log_thread_.join();
            }
            
            std::lock_guard<std::mutex> lock(tx_log_mutex_);
            flush_tx_log_buffer();
            if (tx_log_file_.is_open()) {
                tx_log_file_ << "# UDP Tx Log Stopped at " << get_timestamp() << std::endl;
                tx_log_file_.close();
            }
            std::cout << "[UdpTransport] Tx logging disabled" << std::endl;
        }
    }
    
    void UdpTransport::init_rx_log() {
        std::string log_dir = get_log_directory();
        
        // 创建日志目录
        struct stat st;
        if (stat(log_dir.c_str(), &st) != 0) {
            if (mkdir(log_dir.c_str(), 0755) != 0) {
                std::cerr << "[UdpTransport] Failed to create log directory: " << log_dir 
                          << ", error: " << strerror(errno) << std::endl;
                rx_log_enabled_ = false;
                return;
            }
        }
        
        // 生成日志文件名: udp_rx_YYYYMMDD_HHMMSS_mmm.log
        std::string log_file = log_dir + "/udp_rx_" + get_timestamp() + ".log";
        
        rx_log_file_.open(log_file, std::ios::out | std::ios::app);
        if (!rx_log_file_.is_open()) {
            std::cerr << "[UdpTransport] Failed to open rx log file: " << log_file << std::endl;
            rx_log_enabled_ = false;
            return;
        }
        
        // 写入日志头
        rx_log_file_ << "# UDP Rx Log Started at " << get_timestamp() << std::endl;
        rx_log_file_ << "# Format: [序号] [时间戳] [源IP:端口] [数据长度] [十六进制数据]" << std::endl;
        rx_log_file_ << "# 缓冲模式: 批量写入 (每" << LOG_BATCH_SIZE << "条或" 
                     << LOG_FLUSH_INTERVAL_MS << "ms)" << std::endl;
        rx_log_file_ << "# ================================================" << std::endl;
        rx_log_file_.flush();
        
        // 启动后台写入线程
        rx_log_running_ = true;
        rx_log_thread_ = std::thread(&UdpTransport::rx_log_writer_loop, this);
        
        std::cout << "[UdpTransport] Rx logging enabled (async batch mode): " << log_file << std::endl;
    }
    
    void UdpTransport::rx_log_writer_loop() {
        while (rx_log_running_) {
            std::unique_lock<std::mutex> lock(rx_log_mutex_);
            
            // 等待条件：缓冲区满或超时
            rx_log_cv_.wait_for(lock, std::chrono::milliseconds(LOG_FLUSH_INTERVAL_MS),
                [this] { 
                    return !rx_log_running_ || rx_log_buffer_.size() >= LOG_BATCH_SIZE; 
                });
            
            // 如果有数据，批量写入
            if (!rx_log_buffer_.empty()) {
                for (const auto& entry : rx_log_buffer_) {
                    rx_log_file_ << entry;
                }
                rx_log_file_.flush();
                rx_log_buffer_.clear();
            }
        }
    }
    
    void UdpTransport::enqueue_rx_log(const std::vector<uint8_t>& data, const std::string& src_ip, uint16_t src_port) {
        std::string entry = format_rx_log_entry(data, src_ip, src_port);
        
        {
            std::lock_guard<std::mutex> lock(rx_log_mutex_);
            rx_log_buffer_.push_back(std::move(entry));
            
            // 如果缓冲区达到阈值，通知写入线程
            if (rx_log_buffer_.size() >= LOG_BATCH_SIZE) {
                rx_log_cv_.notify_one();
            }
        }
    }
    
    void UdpTransport::flush_rx_log_buffer() {
        std::lock_guard<std::mutex> lock(rx_log_mutex_);
        if (!rx_log_buffer_.empty() && rx_log_file_.is_open()) {
            for (const auto& entry : rx_log_buffer_) {
                rx_log_file_ << entry;
            }
            rx_log_file_.flush();
            rx_log_buffer_.clear();
        }
    }
    
    std::string UdpTransport::format_rx_log_entry(const std::vector<uint8_t>& data, const std::string& src_ip, uint16_t src_port) {
        std::stringstream ss;
        rx_log_count_++;
        
        // 格式: [序号] [时间戳] [源IP:端口] [数据长度] [十六进制数据]
        ss << "[" << rx_log_count_ << "] ";
        ss << get_timestamp() << " ";
        ss << src_ip << ":" << src_port << " ";
        ss << data.size() << " ";
        
        // 写入十六进制数据
        ss << std::hex << std::setfill('0');
        for (size_t i = 0; i < data.size(); ++i) {
            ss << std::setw(2) << static_cast<int>(data[i]);
            if (i < data.size() - 1) {
                ss << " ";
            }
        }
        ss << std::dec;  // 恢复十进制
        
        // 添加人类可读的注释
        if (data.size() >= 4) {
            uint8_t channel = data[0];
            uint16_t serial = (static_cast<uint16_t>(data[2]) << 8) | data[1];
            ss << "  # channel=0x" << std::hex << std::setw(2) << static_cast<int>(channel) 
               << std::dec << " serial=" << serial;
        }
        
        ss << std::endl;
        return ss.str();
    }
    
    void UdpTransport::enable_rx_logging(bool enable) {
        if (enable == rx_log_enabled_) {
            return;
        }
        
        if (enable) {
            rx_log_enabled_ = true;
            init_rx_log();
        } else {
            rx_log_enabled_ = false;
            rx_log_running_ = false;
            rx_log_cv_.notify_all();
            
            if (rx_log_thread_.joinable()) {
                rx_log_thread_.join();
            }
            
            std::lock_guard<std::mutex> lock(rx_log_mutex_);
            flush_rx_log_buffer();
            if (rx_log_file_.is_open()) {
                rx_log_file_ << "# UDP Rx Log Stopped at " << get_timestamp() << std::endl;
                rx_log_file_.close();
            }
            std::cout << "[UdpTransport] Rx logging disabled" << std::endl;
        }
    }
}
