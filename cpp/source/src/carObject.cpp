#include "carObject.h"

#include <chrono>
#include <iomanip>
#include <nlohmann/json.hpp>
#include <sstream>
#include <thread>
#include <utility>

#include "protocol.h"

namespace rosmaster {
    namespace {
        // steady_clock 换算成秒；跨平台单调，不受系统时间调整影响
        double now_seconds() {
            using clock = std::chrono::steady_clock;
            return std::chrono::duration<double>(clock::now().time_since_epoch()).count();
        }
    } // namespace

    CarObject::CarObject(const CarOptions& options, std::shared_ptr<ErrorSink> sink)
        : options_(options), sink_(std::move(sink)) {
        ws_.set_on_message([this](const std::string& wire) { on_message(wire); });
        // 断线：把在等的服务请求全部丢掉（不唤醒，等的人自己超时）
        ws_.set_on_close([this] { calls_.clear(); });
    }

    CarObject::~CarObject() {
        disconnect();
    }

    bool CarObject::connect(const std::string& ip, std::uint16_t port) {
        std::string error;
        if (!ws_.open(ip, port, options_.connect_timeout, &error)) {
            report("连接 " + ip + ":" + std::to_string(port) + " 失败：" + error);
            return false;
        }

        // 顺序固定：三路订阅 + 一路广告。不依赖 rosbridge 的"自动广告"分支。
        ws_.send_text(detail::make_subscribe(
            detail::next_id("sub"), options_.topics.scan, detail::kScanType, options_.queue_length));
        ws_.send_text(detail::make_subscribe(
            detail::next_id("sub"), options_.topics.odom, detail::kOdomType, options_.queue_length));
        ws_.send_text(detail::make_subscribe(
            detail::next_id("sub"), options_.topics.imu, detail::kImuType, options_.queue_length));
        ws_.send_text(
            detail::make_advertise(detail::next_id("pub"), options_.topics.cmd, detail::kTwistType));

        if (options_.settle > 0.0) {
            std::this_thread::sleep_for(std::chrono::duration<double>(options_.settle));
        }
        return true;
    }

    void CarObject::disconnect() {
        ws_.close();
        calls_.clear();
    }

    bool CarObject::is_connected() const {
        return ws_.is_open();
    }

    ResponseCode CarObject::publish_vel(double vx, double vy, double wz) {
        if (!is_connected()) {
            report("未连接，速度指令没有发出去");
            return ResponseCode::LossConnection;
        }
        if (!ws_.send_text(detail::make_publish_twist(options_.topics.cmd, vx, vy, wz))) {
            report("速度指令发送失败：WebSocket 不在打开状态");
            return ResponseCode::LossConnection;
        }
        ++cmd_count_;
        last_cmd_at_ = now_seconds();
        return ResponseCode::Success;
    }

    ResponseCode CarObject::take_laser(LaserFrame& out) {
        if (!is_connected()) {
            report("未连接");
            return ResponseCode::LossConnection;
        }
        return laser_.take(out) ? ResponseCode::Success : ResponseCode::Empty;
    }

    ResponseCode CarObject::peek_laser(LaserFrame& out) const {
        if (!is_connected()) {
            return ResponseCode::LossConnection;
        }
        return laser_.peek(out) ? ResponseCode::Success : ResponseCode::Empty;
    }

    ResponseCode CarObject::take_imu(ImuFrame& out) {
        if (!is_connected()) {
            report("未连接");
            return ResponseCode::LossConnection;
        }
        return imu_.take(out) ? ResponseCode::Success : ResponseCode::Empty;
    }

    ResponseCode CarObject::peek_imu(ImuFrame& out) const {
        if (!is_connected()) {
            return ResponseCode::LossConnection;
        }
        return imu_.peek(out) ? ResponseCode::Success : ResponseCode::Empty;
    }

    ResponseCode CarObject::peek_odom(OdomPose& out) const {
        if (!is_connected()) {
            return ResponseCode::LossConnection;
        }
        return odom_.peek(out) ? ResponseCode::Success : ResponseCode::Empty;
    }

    ResponseCode CarObject::get_transform(FrameId target, FrameId source, Transform& out) {
        if (!is_connected()) {
            report("未连接，无法查询坐标变换");
            return ResponseCode::LossConnection;
        }

        const std::string id = detail::next_id("tf");
        calls_.add(id);

        if (!ws_.send_text(
                detail::make_call_service(id, options_.topics.tf_service, detail::kTfServiceType, target, source))) {
            calls_.discard(id);
            report("坐标变换请求发送失败：WebSocket 不在打开状态");
            return ResponseCode::LossConnection;
        }

        std::string wire;
        if (!calls_.wait(id, options_.tf_timeout, &wire)) {
            std::ostringstream message;
            message << "坐标变换查询超时：" << std::fixed << std::setprecision(1) << options_.tf_timeout
                    << " 秒内没有收到 " << options_.topics.tf_service << " 的回应（服务没起，或网络不通）";
            report(message.str());
            return ResponseCode::LossConnection;
        }

        std::string error;
        if (!detail::parse_transform_response(wire, target, source, out, &error)) {
            report(error);
            return ResponseCode::LossConnection;
        }
        return ResponseCode::Success;
    }

    void CarObject::on_message(const std::string& wire) {
        // rosbridge 会把 inf/nan 写成 Infinity / NaN，先洗成合法 JSON
        const std::string clean = detail::sanitize(wire);
        const nlohmann::json document = nlohmann::json::parse(clean, nullptr, false);
        if (document.is_discarded() || !document.is_object()) {
            return;
        }

        const auto op_it = document.find("op");
        if (op_it == document.end() || !op_it->is_string()) {
            return;
        }
        const std::string& op = op_it->get_ref<const std::string&>();

        if (op == "status") {
            if (document.value("level", std::string{}) == "error") {
                report("rosbridge 报错：" + document.value("msg", std::string{}));
            }
            return;
        }

        if (op == "service_response") {
            const auto id_it = document.find("id");
            if (id_it != document.end() && id_it->is_string()) {
                // 查不到 id 的迟到回包会在 fulfill 里被丢掉
                calls_.fulfill(id_it->get<std::string>(), wire);
            }
            return;
        }

        if (op != "publish") {
            return;
        }

        const auto topic_it = document.find("topic");
        const auto msg_it = document.find("msg");
        if (topic_it == document.end() || !topic_it->is_string() || msg_it == document.end()) {
            return;
        }
        const std::string& topic = topic_it->get_ref<const std::string&>();
        const double received_at = now_seconds();

        if (topic == options_.topics.odom) {
            OdomPose pose;
            if (detail::parse_odom(*msg_it, received_at, pose)) {
                odom_.put(pose);
            } else {
                report("忽略一帧无法解析的 " + topic + " 数据");
            }
        } else if (topic == options_.topics.scan) {
            LaserFrame frame;
            if (detail::parse_laser_scan(*msg_it, received_at, frame)) {
                laser_.put(frame);
            } else {
                report("忽略一帧无法解析的 " + topic + " 数据");
            }
        } else if (topic == options_.topics.imu) {
            ImuFrame frame;
            if (detail::parse_imu(*msg_it, received_at, frame)) {
                imu_.put(frame);
            } else {
                report("忽略一帧无法解析的 " + topic + " 数据");
            }
        }
    }

    void CarObject::report(const std::string& text) {
        if (sink_) {
            sink_->set(text);
        }
    }

    std::string CarObject::diagnose_text() const {
        const double now = now_seconds();
        std::ostringstream out;

        const auto channel = [&out, now](const char* name,
                                         std::uint64_t count,
                                         double rate_hz,
                                         double last_at,
                                         const std::string& extra) {
            out << name << "：" << count << " 帧";
            if (rate_hz > 0.0) {
                out << "，约 " << std::fixed << std::setprecision(1) << rate_hz << " Hz";
            }
            if (count > 0) {
                out << "，最近一帧 " << std::fixed << std::setprecision(2) << (now - last_at) << " s 前" << extra;
            } else {
                out << "（还没有数据）";
            }
            out << "\n";
        };

        channel(options_.topics.scan.c_str(), laser_.count(), laser_.rate_hz(), laser_.last_at(), "");

        channel(options_.topics.imu.c_str(), imu_.count(), imu_.rate_hz(), imu_.last_at(), "");

        std::string odom_extra;
        OdomPose pose;
        if (odom_.peek(pose)) {
            std::ostringstream pos;
            pos << std::fixed << std::setprecision(3) << "，位姿 (" << pose.position.x << ", " << pose.position.y
                << ", yaw " << pose.yaw_rad << ")";
            odom_extra = pos.str();
        }
        channel(options_.topics.odom.c_str(), odom_.count(), odom_.rate_hz(), odom_.last_at(), odom_extra);

        const std::uint64_t commands = cmd_count_.load();
        out << options_.topics.cmd << "：已发 " << commands << " 帧";
        if (commands > 0) {
            out << "，最近 " << std::fixed << std::setprecision(2) << (now - last_cmd_at_.load()) << " s 前";
        } else {
            out << "（还没发过）";
        }
        out << "\n";
        return out.str();
    }

} // namespace rosmaster
