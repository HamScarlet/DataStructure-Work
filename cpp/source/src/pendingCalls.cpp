#include "pendingCalls.h"

#include <chrono>
#include <utility>

namespace rosmaster {

    void PendingCalls::add(const std::string& id) {
        std::lock_guard<std::mutex> lock(mu_);
        entries_[id] = std::make_shared<Entry>();
    }

    void PendingCalls::discard(const std::string& id) {
        std::lock_guard<std::mutex> lock(mu_);
        entries_.erase(id);
    }

    bool PendingCalls::wait(const std::string& id, double timeout_s, std::string* wire) {
        std::shared_ptr<Entry> entry;
        {
            std::lock_guard<std::mutex> lock(mu_);
            const auto it = entries_.find(id);
            if (it == entries_.end()) {
                return false;
            }
            entry = it->second;
        }

        bool finished = false;
        std::string payload;
        {
            std::unique_lock<std::mutex> lock(entry->mu);
            finished = entry->cv.wait_for(lock, std::chrono::duration<double>(timeout_s), [&entry] {
                return entry->done;
            });
            payload = entry->wire;
        }

        // 无论成功还是超时，都把自己的登记摘掉（回包晚到时查不到就丢）
        {
            std::lock_guard<std::mutex> lock(mu_);
            const auto it = entries_.find(id);
            if (it != entries_.end() && it->second == entry) {
                entries_.erase(it);
            }
        }

        if (finished && wire != nullptr) {
            *wire = std::move(payload);
        }
        return finished;
    }

    void PendingCalls::fulfill(const std::string& id, std::string wire) {
        std::shared_ptr<Entry> entry;
        {
            std::lock_guard<std::mutex> lock(mu_);
            const auto it = entries_.find(id);
            if (it == entries_.end()) {
                return; // 迟到回包 / 已经被超时摘掉
            }
            entry = it->second;
            entries_.erase(it);
        }
        {
            std::lock_guard<std::mutex> lock(entry->mu);
            entry->wire = std::move(wire);
            entry->done = true;
        }
        entry->cv.notify_all();
    }

    void PendingCalls::clear() {
        std::lock_guard<std::mutex> lock(mu_);
        entries_.clear();
    }

    std::size_t PendingCalls::size() const {
        std::lock_guard<std::mutex> lock(mu_);
        return entries_.size();
    }

} // namespace rosmaster
