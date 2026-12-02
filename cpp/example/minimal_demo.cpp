//
// Created by qwjioks on 2026/11/25.
//

/*
 * 最小闭环：连接 → 读起点 → 发一帧速度 → 读终点 → 算位移。
 *
 * 注意：
 * 1. 发一帧速度只维持约 0.5 秒（远端看门狗），所以这里 sleep 1 秒就够了。
 * 2. 刚连上时可能还没有 /odom，所以要等一会儿，不能直接读。
 */

#include <chrono>
#include <iostream>
#include <thread>

#include <rosmaster/car.h>

int main() {
    rosmaster::Car car;

    if (!car.try_connect("192.168.143.129")) {  // 端口默认 9090
        std::cerr << "连接失败：" << car.last_error() << "\n";
        return 1;
    }

    std::cout << car.diagnose_text();

    // 等第一帧 /odom（最多 2 秒）
    rosmaster::OdomPose before{};
    bool got = false;
    for (int attempt = 0; attempt < 40 && !got; ++attempt) {
        got = car.get_odom_pose(before) == rosmaster::ResponseCode::Success;
        if (!got) {
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
        }
    }
    if (!got) {
        std::cerr << "2 秒内没收到 /odom：" << car.last_error() << "\n";
        car.terminate();
        return 1;
    }
    std::cout << "起点：" << before.position << "\n";

    if (car.send_vel_cmd(0.2) != rosmaster::ResponseCode::Success) {
        std::cerr << "发速度失败：" << car.last_error() << "\n";
        car.terminate();
        return 1;
    }
    std::this_thread::sleep_for(std::chrono::seconds(1));
    car.stop();

    rosmaster::OdomPose after{};
    if (car.get_odom_pose(after) != rosmaster::ResponseCode::Success) {
        std::cerr << "读终点失败：" << car.last_error() << "\n";
        car.terminate();
        return 1;
    }

    std::cout << "终点：" << after.position << "\n";
    std::cout << "位移：" << (after.position - before.position).norm() << " m\n";
    std::cout << "\n" << car.diagnose_text();

    car.terminate();
    return 0;
}
