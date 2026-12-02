//
// Created by qwjioks on 2026/11/24.
//

#include "rosmaster/car.h"

#include <cassert>
#include <cmath>
#include <sstream>
#include <utility>

#include "carObject.h"
#include "errorSink.h"

namespace rosmaster {

    Car::Car() : Car(CarOptions{}) {}

    Car::Car(const CarOptions& options)
        : options_(options), error_sink_(std::make_shared<ErrorSink>()) {}

    Car::~Car() = default;

    std::shared_ptr<CarObject> Car::snapshot() const {
        std::lock_guard<std::mutex> lock(mu_);
        return state_;
    }

    namespace {
        // 把 state_ 摘下来；返回的对象在离开作用域时析构（析构里 join 回调线程）
        std::shared_ptr<CarObject> detach(std::mutex& mu, std::shared_ptr<CarObject>& slot) {
            std::lock_guard<std::mutex> lock(mu);
            std::shared_ptr<CarObject> old = std::move(slot);
            slot.reset();
            return old;
        }
    } // namespace

    bool Car::try_connect(std::string ip, std::uint16_t port) {
        std::lock_guard<std::mutex> connect_lock(connect_mu_);

        std::shared_ptr<CarObject> old;
        {
            std::lock_guard<std::mutex> lock(mu_);
            if (state_ && state_->is_connected()) {
                error_sink_->set("already connected：要换连接请先 terminate()，或用 try_reconnect()");
                return false;
            }
            old = std::move(state_);
            state_.reset();
        }
        old.reset();

        auto fresh = std::make_shared<CarObject>(options_, error_sink_);
        if (!fresh->connect(ip, port)) {
            fresh->disconnect();
            return false;
        }

        {
            std::lock_guard<std::mutex> lock(mu_);
            last_ip_ = std::move(ip);
            last_port_ = port;
            state_ = std::move(fresh);
        }
        return true;
    }

    bool Car::try_reconnect() {
        std::lock_guard<std::mutex> connect_lock(connect_mu_);

        std::string ip;
        std::uint16_t port = 9090;
        {
            std::lock_guard<std::mutex> lock(mu_);
            if (last_ip_.empty()) {
                error_sink_->set("还没连过任何地址，无法重连");
                return false;
            }
            ip = last_ip_;
            port = last_port_;
        }

        auto old = detach(mu_, state_);
        old.reset();

        auto fresh = std::make_shared<CarObject>(options_, error_sink_);
        if (!fresh->connect(ip, port)) {
            fresh->disconnect();
            return false;
        }

        {
            std::lock_guard<std::mutex> lock(mu_);
            state_ = std::move(fresh);
        }
        return true;
    }

    void Car::terminate() {
        std::lock_guard<std::mutex> connect_lock(connect_mu_);
        auto old = detach(mu_, state_);
        old.reset();
    }

    ResponseCode Car::send_vel_cmd(double vx, double vy, double wz) {
        const bool finite = std::isfinite(vx) && std::isfinite(vy) && std::isfinite(wz);
        assert(finite && "send_vel_cmd: 速度必须是有限数值（远端收到 NaN/Inf 会整车停车）");
        if (!finite) {
            error_sink_->set("速度指令含 NaN/Infinity，已丢弃（远端会整车停车）");
            return ResponseCode::LossConnection;
        }

        const auto state = snapshot();
        if (!state) {
            error_sink_->set("未连接，速度指令没有发出去");
            return ResponseCode::LossConnection;
        }
        return state->publish_vel(vx, vy, wz);
    }

    void Car::stop() {
        (void)send_vel_cmd(0.0, 0.0, 0.0);
    }

    ResponseCode Car::get_laser_frame(LaserFrame& out) {
        const auto state = snapshot();
        if (!state) {
            return ResponseCode::LossConnection;
        }
        return state->take_laser(out);
    }

    ResponseCode Car::peek_laser_frame(LaserFrame& out) const {
        const auto state = snapshot();
        if (!state) {
            return ResponseCode::LossConnection;
        }
        return state->peek_laser(out);
    }

    ResponseCode Car::get_imu_frame(ImuFrame& out) {
        const auto state = snapshot();
        if (!state) {
            return ResponseCode::LossConnection;
        }
        return state->take_imu(out);
    }

    ResponseCode Car::peek_imu_frame(ImuFrame& out) const {
        const auto state = snapshot();
        if (!state) {
            return ResponseCode::LossConnection;
        }
        return state->peek_imu(out);
    }

    ResponseCode Car::get_odom_pose(OdomPose& out) const {
        const auto state = snapshot();
        if (!state) {
            return ResponseCode::LossConnection;
        }
        return state->peek_odom(out);
    }

    ResponseCode Car::get_transform(FrameId target, FrameId source, Transform& out) {
        const auto state = snapshot();
        if (!state) {
            error_sink_->set("未连接，无法查询坐标变换");
            return ResponseCode::LossConnection;
        }
        return state->get_transform(target, source, out);
    }

    bool Car::is_connected() const {
        const auto state = snapshot();
        return state != nullptr && state->is_connected();
    }

    std::string Car::last_error() const {
        return error_sink_->get();
    }

    std::string Car::diagnose_text() const {
        const auto state = snapshot();

        std::string ip;
        std::uint16_t port = 9090;
        {
            std::lock_guard<std::mutex> lock(mu_);
            ip = last_ip_;
            port = last_port_;
        }

        std::ostringstream out;
        out << "端点：" << (ip.empty() ? std::string("从没连接过") : ip + ":" + std::to_string(port))
            << "    连接：" << (state ? (state->is_connected() ? "正常" : "断开") : "未连接") << "\n";
        if (state) {
            out << state->diagnose_text();
        } else {
            out << "（没有连接，无数据）\n";
        }
        return out.str();
    }

} // namespace rosmaster
