#pragma once

/*
 * IXWebSocket 的薄封装。
 *
 * 只做四件事：带超时地连、关、发文本、把收到的文本交给上层。
 * 回调永远在 IXWebSocket 自己的线程里跑——上层（CarObject）在这里只写邮箱，
 * 绝不调用用户代码。
 */

#include <condition_variable>
#include <cstdint>
#include <functional>
#include <ixwebsocket/IXWebSocket.h>
#include <mutex>
#include <string>

namespace rosmaster {
    class WsClient {
    public:
        using MessageHandler = std::function<void(const std::string&)>;
        using CloseHandler = std::function<void()>;

        WsClient();
        ~WsClient();

        WsClient(const WsClient&) = delete;
        WsClient& operator=(const WsClient&) = delete;

        // 必须在 open() 之前设置
        void set_on_message(MessageHandler handler);

        // 连接建立之后再断开时回调（连接失败不会调）；用来清掉在等的服务请求
        void set_on_close(CloseHandler handler);

        // 阻塞到握手完成 / 失败 / 超时。失败时 *error 里带上原因。
        bool open(const std::string& ip, std::uint16_t port, double timeout_s, std::string* error);

        // 幂等；会 join 掉内部线程
        void close();

        bool is_open() const;

        // 线程安全
        bool send_text(const std::string& text);

    private:
        void handle(const ix::WebSocketMessagePtr& message);

        ix::WebSocket ws_;
        mutable std::mutex mu_;
        std::condition_variable cv_;
        bool opened_ = false;
        bool failed_ = false;
        bool closed_ = false;
        std::string error_{};
        MessageHandler on_message_{};
        CloseHandler on_close_{};
    };
} // namespace rosmaster
