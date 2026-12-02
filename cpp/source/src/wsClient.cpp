#include "wsClient.h"

#include <chrono>
#include <ixwebsocket/IXNetSystem.h>
#include <utility>

namespace rosmaster {
    namespace {
        /*
         * Windows 上必须先 WSAStartup，IXWebSocket 自己不会调（见它的 docs/usage.md）。
         * 用函数内静态量保证只初始化一次；故意不调 uninitNetSystem()——本库可能有
         * 多个连接/多个 Car 同时存在，进程退出时由系统回收即可。
         */
        void ensure_net_system() {
            static const bool initialized = ix::initNetSystem();
            (void)initialized;
        }
    } // namespace

    WsClient::WsClient() {
        ensure_net_system();
    }

    WsClient::~WsClient() {
        close();
    }

    void WsClient::set_on_message(MessageHandler handler) {
        on_message_ = std::move(handler);
    }

    void WsClient::set_on_close(CloseHandler handler) {
        on_close_ = std::move(handler);
    }

    bool WsClient::open(const std::string& ip, std::uint16_t port, double timeout_s, std::string* error) {
        {
            std::lock_guard<std::mutex> lock(mu_);
            opened_ = false;
            failed_ = false;
            closed_ = false;
            error_.clear();
        }

        ws_.setUrl("ws://" + ip + ":" + std::to_string(port));
        ws_.disableAutomaticReconnection();
        ws_.setHandshakeTimeout(static_cast<int>(timeout_s > 1.0 ? timeout_s : 1.0));
        ws_.setOnMessageCallback([this](const ix::WebSocketMessagePtr& message) { handle(message); });
        ws_.start();

        std::unique_lock<std::mutex> lock(mu_);
        const auto deadline = std::chrono::steady_clock::now() +
                              std::chrono::milliseconds(static_cast<long long>(timeout_s * 1000.0));
        const bool signalled = cv_.wait_until(lock, deadline, [this] { return opened_ || failed_; });
        if (!signalled) {
            lock.unlock();
            ws_.stop();
            if (error != nullptr) {
                *error = "连接超时";
            }
            return false;
        }
        if (!opened_) {
            std::string reason = error_.empty() ? "握手失败" : error_;
            lock.unlock();
            ws_.stop();
            if (error != nullptr) {
                *error = reason;
            }
            return false;
        }
        return true;
    }

    void WsClient::close() {
        ws_.stop();
    }

    bool WsClient::is_open() const {
        return ws_.getReadyState() == ix::ReadyState::Open;
    }

    bool WsClient::send_text(const std::string& text) {
        if (!is_open()) {
            return false;
        }
        return ws_.send(text).success;
    }

    void WsClient::handle(const ix::WebSocketMessagePtr& message) {
        switch (message->type) {
        case ix::WebSocketMessageType::Open: {
            {
                std::lock_guard<std::mutex> lock(mu_);
                opened_ = true;
            }
            cv_.notify_all();
            break;
        }
        case ix::WebSocketMessageType::Error: {
            {
                std::lock_guard<std::mutex> lock(mu_);
                failed_ = true;
                error_ = message->errorInfo.reason.empty() ? "WebSocket 错误（IXWebSocket 没有给出原因）"
                                                          : message->errorInfo.reason;
            }
            cv_.notify_all();
            break;
        }
        case ix::WebSocketMessageType::Close: {
            bool was_open = false;
            {
                std::lock_guard<std::mutex> lock(mu_);
                closed_ = true;
                if (!opened_) {
                    failed_ = true;
                } else {
                    was_open = true;
                }
            }
            cv_.notify_all();
            if (was_open && on_close_) {
                on_close_();
            }
            break;
        }
        case ix::WebSocketMessageType::Message: {
            if (!message->binary && on_message_) {
                on_message_(message->str);
            }
            break;
        }
        default:
            break;
        }
    }
} // namespace rosmaster
