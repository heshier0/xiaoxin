#pragma once

#include <vector>
#include <cstdint>
#include <string>
#include <thread>
#include <mutex>
#include <queue>
#include <atomic>
#include <functional>
#include <condition_variable>
#include <unordered_map>
#include <optional>

#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <fstream>
#include <iomanip>
#include <ctime>

#include "modbus.h"

namespace udp {
    struct frame_t {
        std::unique_ptr<uint8_t[]> buf;  // 动态分配的完整 udp 帧（转发端口 + 序列
        size_t len;
    };

    // 线程安全队列实现
    template<typename T>
    class ThreadSafeQueue {
    public:
        ThreadSafeQueue() = default;
        ThreadSafeQueue(const ThreadSafeQueue&) = delete;
        ThreadSafeQueue& operator=(const ThreadSafeQueue&) = delete;

        void push(T value) {
            {
                std::lock_guard<std::mutex> lock(mutex_);
                queue_.push(std::move(value));
            }
            cv_.notify_one();
        }

        std::optional<T> pop(int timeout_ms) {
            std::unique_lock<std::mutex> lock(mutex_);
            if (!cv_.wait_for(lock, std::chrono::milliseconds(timeout_ms), 
                              [this]{ return !queue_.empty(); })) {
                return std::nullopt; // 超时
            }
            T value = std::move(queue_.front());
            queue_.pop();
            return value;
        }

        bool empty() const {
            std::lock_guard<std::mutex> lock(mutex_);
            return queue_.empty();
        }

    private:
        std::queue<T> queue_;
        mutable std::mutex mutex_;
        std::condition_variable cv_;
    };

class IUdpTransport {
public:
    virtual ~IUdpTransport() = default;

    virtual bool send_data(const std::vector<uint8_t>& data) = 0;
    virtual bool is_valid() = 0;
    virtual void send_udp_frame(udp::frame_t& frame, int retries = 1) = 0;
};

class UdpTransport : public IUdpTransport {
public:
    UdpTransport(const std::string& local_ip, uint16_t local_port,
                 const std::string& remote_ip, uint16_t remote_port,
                 bool enable_tx_log = false,
                 bool enable_rx_log = false);
    ~UdpTransport() override;

    bool send_data(const std::vector<uint8_t>& data) override;
    void send_udp_frame(udp::frame_t& frame, int retries = 1) override;

    bool wait_and_pop(std::vector<uint8_t>& out, int timeout_ms);
    bool is_valid() override { return sockfd_ >= 0; }

    static void pack_udp_frame(uint8_t channel, const uint8_t* payload, size_t payload_len, frame_t& out_frame);
    static int parse_udp_frame_to_modbus_frame(const frame_t* in_frame, ModbusFrame* out_frame);
    static int parse_udp_raw_to_modbus_frame(const uint8_t* data, size_t len, ModbusFrame* out_frame);
    
    void enable_tx_logging(bool enable);
    bool is_tx_logging_enabled() const { return tx_log_enabled_; }
    void enable_rx_logging(bool enable);
    bool is_rx_logging_enabled() const { return rx_log_enabled_; }

        // 禁用拷贝，仅允许智能指针管理
        UdpTransport(const UdpTransport&) = delete;
        UdpTransport& operator=(const UdpTransport&) = delete;
    private:
        int sockfd_;
        std::atomic<bool> running_{false};
        std::thread recv_thread_;
        ThreadSafeQueue<std::vector<uint8_t>> rx_queue_;
        std::mutex send_mutex_;  // 发送互斥锁
        
        static std::atomic<uint16_t> frame_index_;  // 原子变量
        struct sockaddr_in remote_addr_{};
        
        // 发送日志相关 - 使用异步批量写入优化性能
        bool tx_log_enabled_{false};
        std::atomic<bool> tx_log_running_{false};
        std::thread tx_log_thread_;
        std::mutex tx_log_mutex_;
        std::condition_variable tx_log_cv_;
        std::vector<std::string> tx_log_buffer_;  // 内存缓冲
        std::ofstream tx_log_file_;
        uint64_t tx_log_count_{0};
        
        // 接收日志相关 - 使用异步批量写入优化性能
        bool rx_log_enabled_{false};
        std::atomic<bool> rx_log_running_{false};
        std::thread rx_log_thread_;
        std::mutex rx_log_mutex_;
        std::condition_variable rx_log_cv_;
        std::vector<std::string> rx_log_buffer_;  // 内存缓冲
        std::ofstream rx_log_file_;
        uint64_t rx_log_count_{0};
        
        static constexpr size_t LOG_BATCH_SIZE = 100;      // 批量写入阈值
        static constexpr int LOG_FLUSH_INTERVAL_MS = 100;  // 定时刷新间隔
        
        void init_tx_log();
        void tx_log_writer_loop();  // 后台写入线程
        void enqueue_tx_log(const std::vector<uint8_t>& data);  // 仅入队，不阻塞
        void flush_tx_log_buffer();  // 批量写入磁盘
        std::string format_tx_log_entry(const std::vector<uint8_t>& data);
        
        void init_rx_log();
        void rx_log_writer_loop();  // 后台写入线程
        void enqueue_rx_log(const std::vector<uint8_t>& data, const std::string& src_ip, uint16_t src_port);
        void flush_rx_log_buffer();  // 批量写入磁盘
        std::string format_rx_log_entry(const std::vector<uint8_t>& data, const std::string& src_ip, uint16_t src_port);
        
        std::string get_log_directory() const;
        std::string get_timestamp() const;
        
    private:
        void recv_loop();
        void closeSocket();
        static uint8_t checksum8(uint8_t channel, uint16_t serial, const uint8_t* data, size_t len); 
    };

}  // namespace udp
