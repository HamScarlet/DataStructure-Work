#pragma once

/*
 * rosmaster::Car —— 本库唯一的入口。
 *
 * 面向"没学过 ROS 2"的使用者：不用懂 rosbridge、不用装 ROS，连上远端的
 * rosbridge_websocket 就能发速度、读雷达/里程计/IMU、查坐标变换。
 *
 * 三个使用要点：
 * 1. 构造即准备好，但**没有连接**；要 call try_connect()。
 * 2. 所有公开方法都可以从任意线程调用（内部靠加锁的状态快照）。
 *    例外语义：get_transform() 会阻塞调用它的那个线程，最长 tf_timeout。
 * 3. 远端有 0.5 秒看门狗：发一帧速度只维持约 0.5 秒，之后远端自动停车。
 *    本库**不会**替你重复发送。
 *
 * 典型用法见 example/minimal_demo.cpp。
 */

#include <cstdint>
#include <memory>
#include <mutex>
#include <string>

#include "rosmaster/basicType.h"
#include "rosmaster/frameType.h"

namespace rosmaster {

    class CarObject;
    class ErrorSink;

    // 远端话题名与服务名。只有部署方改了名字才需要动这里。
    struct Topics {
        std::string scan = "/scan";
        std::string odom = "/odom";
        std::string imu = "/imu/data";
        std::string cmd = "/cmd_vel";
        std::string tf_service = "/lookup_transform";
    };

    // 构造参数。各项都有默认值，正常使用不用碰。
    struct CarOptions {
        Topics topics{};

        // 建立连接的最长等待（秒）
        double connect_timeout = 5.0;

        // 发出订阅/广告之后额外等的时间（秒），让 DDS 完成发现
        double settle = 0.3;

        // 单次坐标变换查询的最长等待（秒）
        double tf_timeout = 2.0;

        // 订阅时告诉 rosbridge 的队列长度
        int queue_length = 10;
    };

    /*
     * 一台小车。
     *
     * 生命周期：默认构造（或带 CarOptions 构造）→ try_connect() → 反复调用
     * 收发接口 → 析构（或 terminate()）。
     *
     * 线程安全：是。内部只持有一个 shared_ptr<CarObject>，每个方法先从锁内取
     * 快照再干活；连接/断开时整体替换，正在用旧连接的线程不会踩到已销毁的对象。
     * 因此本类不可拷贝、不可移动——就在栈上放一个局部变量。
     */
    class Car {
    public:
        Car();
        explicit Car(const CarOptions& options);
        ~Car();

        Car(const Car&) = delete;
        Car& operator=(const Car&) = delete;
        Car(Car&&) = delete;
        Car& operator=(Car&&) = delete;

        /*
         * 连接远端小车，阻塞到握手完成或超时。
         * 已经连着的时候直接返回 false（last_error() 里写 "already connected"），
         * 要换连接请先 terminate()。
         */
        bool try_connect(std::string ip, std::uint16_t port = 9090);

        // 用上一次的 ip/port 重连；从没连过则返回 false。内部先 terminate()。
        bool try_reconnect();

        // 断开并清理，幂等。之后 is_connected() 为 false，已收到的最后一帧仍可读。
        void terminate();

        // 发一帧速度指令（非阻塞）。远端限幅 |vx|,|vy| < 1，|wz| < 5。
        ResponseCode send_vel_cmd(double vx, double vy = 0.0, double wz = 0.0);

        // 发一帧零速
        void stop();

        // 取走最新一帧激光（消费）；没有新帧 → Empty
        ResponseCode get_laser_frame(LaserFrame& out);

        // 看一眼最近一帧激光（不消费）
        ResponseCode peek_laser_frame(LaserFrame& out) const;

        // 取走最新一帧 IMU（消费）
        ResponseCode get_imu_frame(ImuFrame& out);

        // 看一眼最近一帧 IMU（不消费）
        ResponseCode peek_imu_frame(ImuFrame& out) const;

        // 最新里程计位姿（不消费）
        ResponseCode get_odom_pose(OdomPose& out) const;

        /*
         * 查询坐标变换：把 source 坐标系里的点变到 target 坐标系，
         * 即 p_target = R · p_source + t。
         * 阻塞，最长 tf_timeout；只返回 Success / LossConnection。
         */
        ResponseCode get_transform(FrameId target, FrameId source, Transform& out);

        bool is_connected() const;

        // 最近一次失败的说明；成功路径不会清空它
        std::string last_error() const;

        // 四路通道的帧数 / 实测频率 / 数据新鲜度
        std::string diagnose_text() const;

    private:
        std::shared_ptr<CarObject> snapshot() const;

        CarOptions options_;
        std::shared_ptr<ErrorSink> error_sink_;  // 构造时建一次，跨重连存活

        mutable std::mutex mu_;             // 只保护 state_ / last_ip_ / last_port_
        std::shared_ptr<CarObject> state_;  // 空 = 未连接
        std::string last_ip_;
        std::uint16_t last_port_ = 9090;

        std::mutex connect_mu_;  // 串行化 try_connect / try_reconnect / terminate
    };

} // namespace rosmaster
