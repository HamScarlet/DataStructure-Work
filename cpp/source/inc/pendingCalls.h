#pragma once

/*
 * 一次服务调用的登记与唤醒。
 *
 * 参与的两条线程：
 *   ① 用户线程 —— add() 登记 id，然后 wait() 阻塞等结果
 *   ② 回调线程 —— 收到 service_response 后 fulfill(id, 原文)
 *
 * 断线策略（PLAN §3）：**不唤醒**。clear() 直接把表清空，正在等的线程按自己的
 * 超时返回失败；迟到的回包按 id 查不到就丢弃。表项用 shared_ptr 持有，所以表被
 * 清空时等待方手里的那份仍然有效，不会 use-after-free。
 */

#include <condition_variable>
#include <memory>
#include <mutex>
#include <string>
#include <unordered_map>

namespace rosmaster {
    class PendingCalls {
    public:
        // 登记一个 id（由调用方生成）
        void add(const std::string& id);

        // 发送失败时撤掉登记，避免表里留垃圾
        void discard(const std::string& id);

        // 阻塞等待；超时或登记不存在 → false
        bool wait(const std::string& id, double timeout_s, std::string* wire);

        // 回调线程调用；查不到 id 的迟到回包直接丢弃
        void fulfill(const std::string& id, std::string wire);

        // 断线时调用：清空所有登记，不唤醒
        void clear();

        std::size_t size() const;

    private:
        struct Entry {
            std::mutex mu;
            std::condition_variable cv;
            bool done = false;
            std::string wire;
        };

        mutable std::mutex mu_;
        std::unordered_map<std::string, std::shared_ptr<Entry>> entries_{};
    };
} // namespace rosmaster
