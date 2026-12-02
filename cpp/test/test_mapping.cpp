/*
 * 端到端：连车 → 查坐标变换 → 把 /scan 拼成栅格地图 → 窗口实时显示。
 *
 * 相当于 python_client 里的《边走边建图.py》，但用了 C++ 版的四个模块。
 *
 * 用法：
 *     test_mapping.exe [ip]
 *     test_mapping.exe [ip] --move      # 顺便让它自己走 20 秒
 *
 * 不加 --move 时车不动，只是从原地把四周扫一遍。
 */

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <iostream>
#include <limits>
#include <string>
#include <thread>

#ifdef _WIN32
#include <windows.h>
#endif

#include "check.h"
#include "rosmaster/car.h"
#include "rosmaster/mapView.h"

namespace {
    constexpr double kPi = 3.14159265358979323846;
    constexpr double kResolution = 0.05;
    constexpr int kWidth = 160;   // 8 m
    constexpr int kHeight = 160;  // 8 m

    // 输出目录按可执行文件位置算，避免在仓库里生成 testdata/
    std::filesystem::path output_dir() {
#ifdef _WIN32
        wchar_t buffer[32768];
        const DWORD length = ::GetModuleFileNameW(nullptr, buffer, 32768);
        return std::filesystem::path(std::wstring(buffer, buffer + length)).parent_path().parent_path() /
               std::filesystem::path(TEST_OUT_DIR);
#else
        return std::filesystem::path(TEST_OUT_DIR);
#endif
    }

    struct GridContext {
        double origin_x = -kWidth * kResolution * 0.5;
        double origin_y = -kHeight * kResolution * 0.5;

        bool to_cell(double x, double y, int& cx, int& cy) const {
            cx = static_cast<int>(std::floor((x - origin_x) / kResolution));
            cy = static_cast<int>(std::floor((y - origin_y) / kResolution));
            return cx >= 0 && cy >= 0 && cx < kWidth && cy < kHeight;
        }
    };
} // namespace

int main(int argc, char** argv) {
    std::string ip = "192.168.143.129";
    bool move = false;
    for (int i = 1; i < argc; ++i) {
        const std::string argument = argv[i];
        if (argument == "--move") {
            move = true;
        } else {
            ip = argument;
        }
    }

    rosmaster::CarOptions options;
    options.connect_timeout = 5.0;
    options.tf_timeout = 2.0;
    rosmaster::Car car(options);

    if (!car.try_connect(ip)) {
        std::cerr << "连接 " << ip << " 失败：" << car.last_error() << "\n";
        return 1;
    }
    std::cout << "已连接 " << ip << "，" << (move ? "会自己走" : "原地扫") << " 20 秒\n";

    // ---------------------------------------------------------- 等数据 + 查 tf
    rosmaster::OdomPose pose{};
    bool got_pose = false;
    for (int attempt = 0; attempt < 60 && !got_pose; ++attempt) {
        got_pose = car.get_odom_pose(pose) == rosmaster::ResponseCode::Success;
        if (!got_pose) {
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
        }
    }
    CHECK(got_pose);

    rosmaster::Transform base_from_laser;
    rosmaster::Transform odom_from_base;
    CHECK(car.get_transform(rosmaster::FrameId::BaseLink, rosmaster::FrameId::LaserLink, base_from_laser) ==
          rosmaster::ResponseCode::Success);
    CHECK(car.get_transform(rosmaster::FrameId::Odom, rosmaster::FrameId::BaseLink, odom_from_base) ==
          rosmaster::ResponseCode::Success);
    if (!got_pose) {
        std::cerr << car.last_error() << "\n";
        car.terminate();
        return 1;
    }
    std::cout << "雷达安装位姿：t=(" << base_from_laser.translation.x << ", " << base_from_laser.translation.y
              << ")，偏航 " << base_from_laser.rotation.yaw() * 180.0 / kPi << "°\n";

    std::string window_error;
    auto view = rosmaster::MapView::create("rosmaster 实时建图", &window_error);
    if (!view) {
        std::cout << "（没有窗口，继续跑：" << window_error << "）\n";
    }

    rosmaster::GridMap map(kWidth, kHeight, kResolution);
    const GridContext grid;
    const double start_x = pose.position.x;
    const double start_y = pose.position.y;

    // 每束激光 -> odom 坐标下的点
    const auto beam_to_world = [&](const rosmaster::LaserFrame& scan, std::size_t index, const rosmaster::OdomPose& current,
                                   double& wx, double& wy) {
        const double range = scan.ranges[index];
        const double bearing = scan.angle_at(static_cast<int>(index));
        const rosmaster::Vector3 in_laser{range * std::cos(bearing), range * std::sin(bearing), 0.0};
        const rosmaster::Vector3 in_base = base_from_laser.apply(in_laser);
        const double c = std::cos(current.yaw_rad);
        const double s = std::sin(current.yaw_rad);
        wx = current.position.x + in_base.x * c - in_base.y * s;
        wy = current.position.y + in_base.x * s + in_base.y * c;
    };

    // 某个度数扇区内的最小有效距离（已换到车体坐标系）
    const auto clearance = [&](const rosmaster::LaserFrame& scan, double lo_deg, double hi_deg) {
        double best = std::numeric_limits<double>::infinity();
        for (std::size_t i = 0; i < scan.ranges.size(); ++i) {
            const double range = scan.ranges[i];
            if (!std::isfinite(range) || range < scan.range_min || range > scan.range_max) {
                continue;
            }
            const double bearing = scan.angle_at(static_cast<int>(i));
            const rosmaster::Vector3 in_laser{range * std::cos(bearing), range * std::sin(bearing), 0.0};
            const rosmaster::Vector3 in_base = base_from_laser.apply(in_laser);
            const double heading = std::atan2(in_base.y, in_base.x) * 180.0 / kPi;
            if (heading >= lo_deg && heading <= hi_deg) {
                best = std::min(best, range);
            }
        }
        return best;
    };

    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(20);
    std::int64_t frames = 0;
    auto last_command = std::chrono::steady_clock::now();

    while (std::chrono::steady_clock::now() < deadline) {
        if (view && !view->is_open()) {
            break;
        }

        rosmaster::LaserFrame scan;
        if (car.get_laser_frame(scan) != rosmaster::ResponseCode::Success) {
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
            continue;
        }
        rosmaster::OdomPose current{};
        if (car.get_odom_pose(current) != rosmaster::ResponseCode::Success) {
            continue;
        }
        ++frames;

        // 逐束画射线：途中空闲，末端占据
        for (std::size_t i = 0; i < scan.ranges.size(); ++i) {
            const double range = scan.ranges[i];
            if (!std::isfinite(range) || range < scan.range_min || range > scan.range_max) {
                continue;
            }
            double wx = 0.0;
            double wy = 0.0;
            beam_to_world(scan, i, current, wx, wy);

            const int steps = std::max(2, static_cast<int>(range / kResolution));
            for (int step = 1; step < steps; ++step) {
                const double t = static_cast<double>(step) / static_cast<double>(steps);
                const double px = current.position.x + (wx - current.position.x) * t;
                const double py = current.position.y + (wy - current.position.y) * t;
                int cx = 0;
                int cy = 0;
                if (grid.to_cell(px, py, cx, cy) && map.get(cx, cy) != rosmaster::GridMap::OCCUPIED) {
                    map.set(cx, cy, rosmaster::GridMap::FREE);
                }
            }
            int cx = 0;
            int cy = 0;
            if (grid.to_cell(wx, wy, cx, cy)) {
                map.set(cx, cy, rosmaster::GridMap::OCCUPIED);
            }
        }

        if (view) {
            rosmaster::MapMarker marker;
            marker.x = (current.position.x - grid.origin_x) / kResolution - 0.5;
            marker.y = (current.position.y - grid.origin_y) / kResolution - 0.5;
            view->update(map, marker);
        }

        // 简单的避障行驶：正前方近了就转，稍近就慢，否则前进
        if (move && std::chrono::steady_clock::now() - last_command > std::chrono::milliseconds(100)) {
            last_command = std::chrono::steady_clock::now();
            const double front = clearance(scan, -25.0, 25.0);
            const double left = clearance(scan, 25.0, 90.0);
            const double right = clearance(scan, -90.0, -25.0);
            if (front < 0.75) {
                (void)car.send_vel_cmd(0.0, 0.0, (left > right) ? 0.6 : -0.6);
            } else if (front < 1.10) {
                (void)car.send_vel_cmd(0.08, 0.0, 0.0);
            } else {
                (void)car.send_vel_cmd(0.18, 0.0, 0.0);
            }
        }
    }

    car.stop();

    // ------------------------------------------------------------- 收尾与断言
    rosmaster::OdomPose final_pose{};
    car.get_odom_pose(final_pose);
    const double travelled = std::hypot(final_pose.position.x - start_x, final_pose.position.y - start_y);

    const int occupied = map.count(rosmaster::GridMap::OCCUPIED);
    const int free_cells = map.count(rosmaster::GridMap::FREE);
    const int unknown = map.count(rosmaster::GridMap::UNKNOWN);

    std::cout << "帧数 " << frames << "，位移 " << travelled << " m\n";
    std::cout << "栅格：占据 " << occupied << " / 空闲 " << free_cells << " / 未知 " << unknown << "\n";

    CHECK(frames > 5);
    CHECK(occupied > 100);
    CHECK(free_cells > 100);
    if (move) {
        CHECK(travelled > 0.1);
    }

    const std::filesystem::path out = output_dir() / "live_map.yaml";
    std::filesystem::create_directories(out.parent_path());
    std::string error;
    CHECK(map.save(out, &error));
    std::cout << "已存盘：" << out.string() << "\n";

    car.terminate();
    if (view) {
        view->close();
    }
    return test::report("test_mapping");
}
