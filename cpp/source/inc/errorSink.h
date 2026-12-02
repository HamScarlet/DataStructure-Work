#pragma once

/*
 * 错误文本槽。
 *
 * Car 和 CarObject 共享同一份：Car 记录"未连接 / 参数不对"，CarObject 记录
 * "握手失败 / 服务报错 / 帧解析失败"。因为共用同一个对象，terminate() 之后
 * last_error() 还能拿到上一次失败的原因。
 */

#include <mutex>
#include <string>

namespace rosmaster {
    class ErrorSink {
    public:
        void set(std::string text) {
            std::lock_guard<std::mutex> lock(mu_);
            text_ = std::move(text);
        }

        // 空字符串表示"还没出过错"
        std::string get() const {
            std::lock_guard<std::mutex> lock(mu_);
            return text_;
        }

    private:
        mutable std::mutex mu_;
        std::string text_{};
    };
} // namespace rosmaster
