/*
 * 并发压测：多线程同时调用 Car 的各个接口，验证 §3.1 的线程安全契约。
 *
 * 注意：只发 0 速，车不会动。
 *
 * 用法：test_stress.exe [ip]
 */

#include <atomic>
#include <chrono>
#include <cstdlib>
#include <iostream>
#include <string>
#include <thread>
#include <vector>

#include "rosmaster/car.h"

namespace {
    std::atomic<long> g_scan_ok{0};
    std::atomic<long> g_scan_empty{0};
    std::atomic<long> g_odom_ok{0};
    std::atomic<long> g_cmd_ok{0};
    std::atomic<long> g_tf_ok{0};
    std::atomic<long> g_tf_fail{0};
    std::atomic<long> g_lost{0};
} // namespace

int main(int argc, char** argv) {
    const std::string ip = (argc > 1) ? argv[1] : "192.168.143.129";

    rosmaster::CarOptions options;
    options.connect_timeout = 5.0;
    options.tf_timeout = 1.0;
    rosmaster::Car car(options);

    if (!car.try_connect(ip)) {
        std::cerr << "连接 " << ip << " 失败：" << car.last_error() << "\n";
        return 1;
    }

    std::atomic<bool> stop{false};
    const auto count = [](rosmaster::ResponseCode code) {
        switch (code) {
        case rosmaster::ResponseCode::Success:
            return 0;
        case rosmaster::ResponseCode::Empty:
            return 1;
        default:
            return 2;
        }
    };

    const auto worker = [&](int kind) {
        while (!stop.load(std::memory_order_relaxed)) {
            switch (kind) {
            case 0: { // 消费雷达
                rosmaster::LaserFrame frame;
                switch (count(car.get_laser_frame(frame))) {
                case 0: ++g_scan_ok; break;
                case 1: ++g_scan_empty; break;
                default: ++g_lost; break;
                }
                break;
            }
            case 1: { // 读里程计（不消费）
                rosmaster::OdomPose pose;
                (count(car.get_odom_pose(pose)) == 2) ? ++g_lost : ++g_odom_ok;
                break;
            }
            case 2: { // 发零速
                (car.send_vel_cmd(0.0, 0.0, 0.0) == rosmaster::ResponseCode::Success) ? ++g_cmd_ok : ++g_lost;
                break;
            }
            default: { // 查坐标变换
                rosmaster::Transform transform;
                (car.get_transform(rosmaster::FrameId::BaseLink, rosmaster::FrameId::LaserLink, transform) ==
                 rosmaster::ResponseCode::Success)
                    ? ++g_tf_ok
                    : ++g_tf_fail;
                break;
            }
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(2));
        }
    };

    std::cout << "4 线程并发 2 秒 ...\n";
    std::vector<std::thread> threads;
    for (int kind = 0; kind < 4; ++kind) {
        threads.emplace_back(worker, kind);
    }
    std::this_thread::sleep_for(std::chrono::seconds(2));
    stop.store(true);
    for (auto& thread : threads) {
        thread.join();
    }

    car.stop();
    std::cout << "scan 取到=" << g_scan_ok << " scan 空=" << g_scan_empty << " odom=" << g_odom_ok
              << " cmd=" << g_cmd_ok << " tf 成功=" << g_tf_ok << " tf 失败=" << g_tf_fail
              << " 断线=" << g_lost << "\n";
    std::cout << car.diagnose_text();

    car.terminate();
    std::cout << "没有崩溃 / 没有死锁\n";
    return 0;
}
