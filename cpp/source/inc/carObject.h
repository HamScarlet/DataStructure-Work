#pragma once

/*
 * Car 的 pimpl 实体（私有）。
 *
 * 它持有：WsClient、三路邮箱、发送计数。on_message() 跑在 IXWebSocket 的
 * 回调线程里，只做"清洗 JSON → 解析 → 写邮箱"，绝不回调用户代码。
 */

#include <atomic>
#include <cstdint>
#include <memory>
#include <string>

#include "errorSink.h"
#include "mailbox.h"
#include "pendingCalls.h"
#include "rosmaster/car.h"
#include "wsClient.h"

namespace rosmaster {

    class CarObject {
    public:
        CarObject(const CarOptions& options, std::shared_ptr<ErrorSink> sink);
        ~CarObject();

        CarObject(const CarObject&) = delete;
        CarObject& operator=(const CarObject&) = delete;

        // 阻塞到握手完成（最长 connect_timeout），成功后发 4 条订阅/广告
        bool connect(const std::string& ip, std::uint16_t port);
        void disconnect();
        bool is_connected() const;

        ResponseCode publish_vel(double vx, double vy, double wz);

        ResponseCode take_laser(LaserFrame& out);
        ResponseCode peek_laser(LaserFrame& out) const;
        ResponseCode take_imu(ImuFrame& out);
        ResponseCode peek_imu(ImuFrame& out) const;
        ResponseCode peek_odom(OdomPose& out) const;

        ResponseCode get_transform(FrameId target, FrameId source, Transform& out);

        std::string diagnose_text() const;

    private:
        void on_message(const std::string& wire);
        void report(const std::string& text);

        CarOptions options_;
        std::shared_ptr<ErrorSink> sink_;
        WsClient ws_;

        Mailbox<LaserFrame> laser_;
        Mailbox<ImuFrame> imu_;
        Mailbox<OdomPose> odom_;

        PendingCalls calls_;

        std::atomic<std::uint64_t> cmd_count_{0};
        std::atomic<double> last_cmd_at_{0.0};
    };

} // namespace rosmaster
