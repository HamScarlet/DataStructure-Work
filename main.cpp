#include <chrono>
#include <cmath>
#include <iostream>
#include <string>
#include <thread>
#include <cstdlib>

#include <rosmaster/car.h>
#include <rosmaster/mapView.h>

namespace {

constexpr int kMapSize = 200;
constexpr double kResolution = 0.05;
constexpr double kMapHalfSizeMeters = kMapSize * kResolution / 2.0;

bool world_to_cell(double world_x, double world_y,
                   double origin_x, double origin_y,
                   int& cell_x, int& cell_y) {
    cell_x = static_cast<int>(std::floor((world_x - origin_x) / kResolution));
    cell_y = static_cast<int>(std::floor((world_y - origin_y) / kResolution));
    return cell_x >= 0 && cell_x < kMapSize && cell_y >= 0 && cell_y < kMapSize;
}

void trace_scan(rosmaster::GridMap& grid,
                const rosmaster::LaserFrame& scan,
                const rosmaster::OdomPose& pose,
                const rosmaster::Transform& laser_to_base,
                double origin_x, double origin_y) {
    int robot_x = 0;
    int robot_y = 0;
    if (!world_to_cell(pose.position.x, pose.position.y,
                       origin_x, origin_y, robot_x, robot_y)) {
        return;
    }

    const double cos_yaw = std::cos(pose.yaw_rad);
    const double sin_yaw = std::sin(pose.yaw_rad);

    for (std::size_t i = 0; i < scan.ranges.size(); ++i) {
        const double range = scan.ranges[i];
        if (!std::isfinite(range) || range < scan.range_min || range > scan.range_max) {
            continue;
        }

        const double angle = scan.angle_at(i);
        const rosmaster::Vector3 point_laser{
            range * std::cos(angle), range * std::sin(angle), 0.0};
        const rosmaster::Vector3 point_base = laser_to_base.apply(point_laser);
        const double world_x = pose.position.x + cos_yaw * point_base.x - sin_yaw * point_base.y;
        const double world_y = pose.position.y + sin_yaw * point_base.x + cos_yaw * point_base.y;

        int end_x = 0;
        int end_y = 0;
        if (!world_to_cell(world_x, world_y, origin_x, origin_y, end_x, end_y)) {
            continue;
        }

        // Bresenham ray: cells before the return are free; the return is occupied.
        int x = robot_x;
        int y = robot_y;
        const int dx = std::abs(end_x - robot_x);
        const int sx = robot_x < end_x ? 1 : -1;
        const int dy = -std::abs(end_y - robot_y);
        const int sy = robot_y < end_y ? 1 : -1;
        int error = dx + dy;

        while (x != end_x || y != end_y) {
            grid.set(x, y, rosmaster::GridMap::FREE);
            const int doubled_error = 2 * error;
            if (doubled_error >= dy) {
                error += dy;
                x += sx;
            }
            if (doubled_error <= dx) {
                error += dx;
                y += sy;
            }
        }
        grid.set(end_x, end_y, rosmaster::GridMap::OCCUPIED);
    }
}

bool wait_for_first_odom(rosmaster::Car& car, rosmaster::OdomPose& pose) {
    for (int attempt = 0; attempt < 40; ++attempt) {
        if (car.get_odom_pose(pose) == rosmaster::ResponseCode::Success) {
            return true;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
    return false;
}

}  // namespace

int main(int argc, char** argv) {
    const std::string ip = argc > 1 ? argv[1] : "192.168.51.129";

    #ifdef __WIN32
    system("chcp 65001");
    #endif

    std::string view_error;
    auto view = rosmaster::MapView::create("ROSMASTER 最小系统链", &view_error);
    if (!view) {
        std::cerr << "创建地图窗口失败：" << view_error << '\n';
        return 1;
    }

    rosmaster::Car car;
    if (!car.try_connect(ip)) {
        std::cerr << "连接失败：" << car.last_error() << '\n';
        return 1;
    }
    std::cout << car.diagnose_text();

    rosmaster::OdomPose start_pose{};
    if (!wait_for_first_odom(car, start_pose)) {
        std::cerr << "2 秒内没有收到 /odom：" << car.last_error() << '\n';
        car.terminate();
        return 1;
    }

    rosmaster::Transform laser_to_base;
    if (car.get_transform(rosmaster::FrameId::BaseLink,
                          rosmaster::FrameId::LaserLink,
                          laser_to_base) != rosmaster::ResponseCode::Success) {
        std::cerr << "查询雷达到车体的坐标变换失败：" << car.last_error() << '\n';
        car.terminate();
        return 1;
    }

    rosmaster::GridMap grid(kMapSize, kMapSize, kResolution);
    const double origin_x = start_pose.position.x - kMapHalfSizeMeters;
    const double origin_y = start_pose.position.y - kMapHalfSizeMeters;

    std::cout << "连接成功。发送一帧 0.2 m/s 前进指令，约 0.5 秒后由远端看门狗停车。\n";
    if (car.send_vel_cmd(0.2) != rosmaster::ResponseCode::Success) {
        std::cerr << "发送速度失败：" << car.last_error() << '\n';
        car.terminate();
        return 1;
    }

    bool moving = true;
    const auto stop_at = std::chrono::steady_clock::now() + std::chrono::milliseconds(500);
    rosmaster::OdomPose latest_pose = start_pose;

    while (view->is_open()) {
        if (moving && std::chrono::steady_clock::now() >= stop_at) {
            car.stop();
            moving = false;
            if (car.get_odom_pose(latest_pose) == rosmaster::ResponseCode::Success) {
                std::cout << "起点到当前位移："
                          << (latest_pose.position - start_pose.position).norm() << " m\n";
            }
        }

        rosmaster::OdomPose pose{};
        rosmaster::LaserFrame scan{};
        const auto odom_result = car.get_odom_pose(pose);
        const auto scan_result = car.get_laser_frame(scan);
        if (odom_result == rosmaster::ResponseCode::Success &&
            scan_result == rosmaster::ResponseCode::Success) {
            latest_pose = pose;
            trace_scan(grid, scan, pose, laser_to_base, origin_x, origin_y);

            rosmaster::MapMarker marker;
            int marker_x = 0;
            int marker_y = 0;
            if (world_to_cell(pose.position.x, pose.position.y, origin_x, origin_y,
                              marker_x, marker_y)) {
                marker.x = marker_x;
                marker.y = marker_y;
            }
            view->update(grid, marker);
        } else if (!car.is_connected()) {
            std::cerr << "小车连接中断：" << car.last_error() << '\n';
            break;
        }

        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }

    car.stop();
    car.terminate();
    view->close();
    return 0;
}

/* 暂时停用原来的本地测试入口：
#include "Sensor.h"
#include "test.h"

int main(void) {
    test_init();
    while (1) {
        test_loop();
    }
    return 0;
}
*/
