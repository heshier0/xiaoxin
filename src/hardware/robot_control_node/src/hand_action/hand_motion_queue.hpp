#pragma once

#include "hand_action/hand_motion_types.hpp"

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <deque>
#include <functional>
#include <mutex>
#include <thread>

namespace hand_motion {
    using OutputFn = std::function<void(const HandPose&)>;

    struct Progress {
        float progress01{0.f};
        int seg_index{0};
        int seg_total{0};
    };
    using ProgressFn = std::function<void(const Progress&)>;

    class HandMotionQueue {
    public:
        HandMotionQueue() = default;
        ~HandMotionQueue() { stop(); }

        void start(OutputFn out, ProgressFn prog = nullptr, double hz = 50.0) {
            out_ = std::move(out);
            prog_ = std::move(prog);
            period_ = std::chrono::duration<double>(1.0 / hz);
            running_ = true;
            worker_ = std::thread([this] { loop(); });
        }

        void stop() {
            running_ = false;
            cv_.notify_all();
            if (worker_.joinable()) { worker_.join(); }
        }

        void enqueue(Motion m) {
            std::lock_guard<std::mutex> lk(mtx_);
            queue_.push_back(std::move(m));
            cv_.notify_all();
        }

        void cancel_all() {
            std::lock_guard<std::mutex> lk(mtx_);
            queue_.clear();
            cancel_flag_ = true;
            cv_.notify_all();
        }

        void preempt(Motion m) {
            cancel_all();
            enqueue(std::move(m));
        }
    private:
        static double smoothstep_quintic(double t) {
            if (t <= 0.0) return 0.0;
            if (t >= 1.0) return 1.0;
            return 10 * t * t * t - 15 * t * t * t * t + 6 * t * t * t * t * t;
        }

        static uint16_t clamp_u16(int v) {
            if (v < 0) return 0;
            if (v > 4095) return 4095;
            return static_cast<uint16_t>(v);
        }

        static uint16_t lerp_u16(uint16_t a, uint16_t b, double s) {
            const double v = (1.0 - s) * double(a) + s * double(b);
            return clamp_u16(std::lround(v));
        }

        HandPose interpolate(const Segment& seg, double t01) {
            HandPose out = seg.start;
            double s = smoothstep_quintic(t01);
            for (int i = 0; i < DOF; ++i) {
                out.pos[i] = lerp_u16(seg.start.pos[i], seg.goal.pos[i], s);
                out.spd[i] = seg.goal.spd[i];
            }
            return out;
        }

        void loop() {
            while (running_) {
                Motion cur;
                {
                    std::unique_lock<std::mutex> lk(mtx_);
                    cv_.wait(lk, [&] { return !running_ || !queue_.empty(); });
                    if (!running_) break;
                    cur = std::move(queue_.front());
                    queue_.pop_front();
                    cancel_flag_ = false;
                }

                const int total = int(cur.segments.size());
                for (int si = 0; si < total && running_; ++si) {
                    const auto& seg = cur.segments[si];
                    if (seg.duration_sec <= 0.0f) continue;

                    auto start_tp = std::chrono::steady_clock::now();
                    auto dur = std::chrono::duration<double>(seg.duration_sec);

                    while (running_) {
                        if (cancel_flag_) break;

                        auto now = std::chrono::steady_clock::now();
                        double t = std::chrono::duration<double>(now - start_tp).count() / dur.count();
                        if (t >= 1.0) t = 1.0;

                        if (out_) out_(interpolate(seg, t));

                        if (prog_) {
                            Progress p;
                            p.seg_index = si + 1;
                            p.seg_total = total;
                            p.progress01 = float((si + 1) / double(total));
                            prog_(p);
                        }

                        if (t >= 1.0) break;
                        std::this_thread::sleep_for(period_);
                    }

                    if (cancel_flag_) break;
                }
            }
        }
        
    private:
        mutable std::mutex mtx_;
        std::condition_variable cv_;
        std::deque<Motion> queue_;
        std::thread worker_;
        std::atomic_bool running_{false};
        std::atomic_bool cancel_flag_{false};

        OutputFn out_;
        ProgressFn prog_;
        std::chrono::duration<double> period_{0.02};
    };
}
