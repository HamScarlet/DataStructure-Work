/*
 * 现场集成测试：需要一个真实在跑的仿真器。
 *
 * 默认连 192.168.143.129，可以用第一个参数覆盖：
 *     test_live.exe 192.168.143.1**
 *
 * 不注册进 ctest —— 默认的 `ctest` 应当不需要真车。
 */

#include <chrono>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <string>
#include <thread>

#include "check.h"
#include "rosmaster/car.h"

namespace {

    bool wait_for_odom(rosmaster::Car& car, rosmaster::OdomPose& out) {
        for (int attempt = 0; attempt < 60; ++attempt) {
            if (car.get_odom_pose(out) == rosmaster::ResponseCode::Success) {
                return true;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
        }
        return false;
    }

    bool wait_for_scan(rosmaster::Car& car, rosmaster::LaserFrame& out) {
        for (int attempt = 0; attempt < 60; ++attempt) {
            if (car.get_laser_frame(out) == rosmaster::ResponseCode::Success) {
                return true;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
        }
        return false;
    }

} // namespace

int main(int argc, char** argv) {
    const std::string ip = (argc > 1) ? argv[1] : "192.168.143.129";

    rosmaster::CarOptions options;
    options.connect_timeout = 5.0;
    rosmaster::Car car(options);

    if (!car.try_connect(ip)) {
        std::cerr << "连接 " << ip << " 失败：" << car.last_error() << "\n";
        return 1;
    }
    std::cout << "已连接 " << ip << "\n";

    // ---------------------------------------------- 阶段 1：odom 不消费
    rosmaster::OdomPose first{};
    rosmaster::OdomPose second{};
    CHECK(wait_for_odom(car, first));
    CHECK(car.get_odom_pose(second) == rosmaster::ResponseCode::Success);
    CHECK(test::close(first.position.x, second.position.x));
    CHECK(test::close(first.position.y, second.position.y));
    CHECK(test::close(first.received_at, second.received_at));

    // ---------------------------------------------- 阶段 1：scan 读走就空
    rosmaster::LaserFrame scan;
    CHECK(wait_for_scan(car, scan));
    CHECK(scan.ranges.size() > 100);
    CHECK(car.get_laser_frame(scan) == rosmaster::ResponseCode::Empty);
    CHECK(car.peek_laser_frame(scan) == rosmaster::ResponseCode::Success);

    // ---------------------------------------------- 阶段 1：IMU 有帧
    rosmaster::ImuFrame imu;
    if (car.get_imu_frame(imu) != rosmaster::ResponseCode::Success) {
        std::cout << "  注意：暂时没有 IMU 帧\n";
    }

    // ---------------------------------------------- 阶段 2：坐标变换
    rosmaster::Transform transform;
    const auto code =
        car.get_transform(rosmaster::FrameId::BaseLink, rosmaster::FrameId::LaserLink, transform);
    CHECK(code == rosmaster::ResponseCode::Success);
    if (code == rosmaster::ResponseCode::Success) {
        std::cout << "  tf base_link<-laser_link: t=(" << transform.translation.x << ", "
                  << transform.translation.y << ", " << transform.translation.z << ") q=("
                  << transform.rotation.x << ", " << transform.rotation.y << ", " << transform.rotation.z
                  << ", " << transform.rotation.w << ")\n";
        CHECK(test::close(transform.translation.x, 0.043, 1e-6));
        CHECK(test::close(transform.translation.y, 0.0, 1e-6));
        CHECK(test::close(transform.translation.z, 0.11, 1e-6));
        // 绕 Z 转 180°：z≈1、w≈0
        CHECK(std::fabs(std::fabs(transform.rotation.z) - 1.0) < 1e-6);
        CHECK(std::fabs(transform.rotation.w) < 1e-6);
    } else {
        std::cout << "  tf 失败：" << car.last_error() << "\n";
    }

    // 链式合成：odom <- base_link 的 z 应当是 base_footprint 的静态偏移
    rosmaster::Transform chained;
    if (car.get_transform(rosmaster::FrameId::Odom, rosmaster::FrameId::BaseLink, chained) ==
        rosmaster::ResponseCode::Success) {
        CHECK(test::close(chained.translation.z, 0.0714, 1e-4));
    }

    std::cout << "\n" << car.diagnose_text();
    car.terminate();
    return test::report("test_live");
}
