#pragma once

/*
 * 最新帧槽。
 *
 * 语义（对标 Python 版的 pending/last 双字段）：
 *   put()  —— 覆盖式写入，永远只保留最新一帧
 *   take() —— 取走并清空（雷达 / IMU 用）
 *   peek() —— 只读不清（里程计用）
 *
 * 写入方是 IXWebSocket 的回调线程，读出方是用户线程，所以这里必须加锁。
 * 顺带记两个统计量（帧数、首末时刻），诊断用。
 */

#include <cstdint>
#include <mutex>
#include <optional>

namespace rosmaster {
    template <class T>
    class Mailbox {
    public:
        void put(const T& value) {
            std::lock_guard<std::mutex> lock(mu_);
            pending_ = value;
            last_ = value; // peek() 看的是这份，take() 不影响它
            if (count_ == 0) {
                first_at_ = value.received_at;
            }
            last_at_ = value.received_at;
            ++count_;
        }

        bool take(T& out) {
            std::lock_guard<std::mutex> lock(mu_);
            if (!pending_) {
                return false;
            }
            out = std::move(*pending_);
            pending_.reset();
            return true;
        }

        bool peek(T& out) const {
            std::lock_guard<std::mutex> lock(mu_);
            if (!last_) {
                return false;
            }
            out = *last_;
            return true;
        }

        void clear() {
            std::lock_guard<std::mutex> lock(mu_);
            pending_.reset();
            last_.reset();
        }

        bool empty() const {
            std::lock_guard<std::mutex> lock(mu_);
            return !pending_;
        }

        std::uint64_t count() const {
            std::lock_guard<std::mutex> lock(mu_);
            return count_;
        }

        // 最近一帧的 received_at（steady_clock 秒）；从没收到过为 0
        double last_at() const {
            std::lock_guard<std::mutex> lock(mu_);
            return last_at_;
        }

        // 按首末两帧的时间跨度算平均频率；样本太少返回 0
        double rate_hz() const {
            std::lock_guard<std::mutex> lock(mu_);
            if (count_ < 2) {
                return 0.;
            }
            const double span = last_at_ - first_at_;
            if (!(span > 0.2)) {
                return 0.;
            }
            return static_cast<double>(count_ - 1) / span;
        }

    private:
        mutable std::mutex mu_;
        std::optional<T> pending_{}; // take() 取这里
        std::optional<T> last_{};    // peek() 看这里，永远保留最新一帧
        std::uint64_t count_ = 0;
        double first_at_ = 0.;
        double last_at_ = 0.;
    };
} // namespace rosmaster
