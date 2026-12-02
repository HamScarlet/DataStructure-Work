/*
 * 开环建图实验：只用公开 API（Car / GridMap / MapView）建图，
 * 运动完全靠"定时发速度"，不看传感器反馈。
 *
 * 验证阶段会用到用户拿不到的东西：test/map 里那份真值地图。
 * 它只参与打分，不参与建图——建图过程里一行都没碰过它。
 *
 * 用法：
 *     test_map_openloop.exe [ip] [straight|turn|square|patrol|all]
 *     默认 all，窗口会一直显示最新地图。
 */

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <iostream>
#include <limits>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#ifdef _WIN32
#include <windows.h>
#endif

#include "check.h"
#include "rosmaster/car.h"
#include "rosmaster/gridMap.h"
#include "rosmaster/mapView.h"

namespace {

    constexpr double kPi = 3.14159265358979323846;
    constexpr double kResolution = 0.05;
    constexpr int kWidth = 160;   // 8 m
    constexpr int kHeight = 160;  // 8 m
    constexpr double kMapOriginX = -kWidth * kResolution * 0.5;
    constexpr double kMapOriginY = -kHeight * kResolution * 0.5;

    // --deskew：按 odom 的角速度把每一束激光转回"当前"朝向（去掉旋转拖影）。
    // 这是调用方的建图算法，不属于库的功能。
    bool g_deskew = false;

    // 真值图的元信息（来自 test/map/maze_3_6x6.yaml 的 origin 字段）。
    // 注意：GridMap::load 会跳过 origin，所以评分时自己带上——这正是"验证时才用的数据"。
    constexpr double kTruthOriginX = -2.58;
    constexpr double kTruthOriginY = -3.58;

    std::filesystem::path executable_dir() {
#ifdef _WIN32
        wchar_t buffer[32768];
        const DWORD length = ::GetModuleFileNameW(nullptr, buffer, 32768);
        return std::filesystem::path(std::wstring(buffer, buffer + length)).parent_path();
#else
        return std::filesystem::current_path();
#endif
    }

    std::filesystem::path build_dir() {
        return executable_dir().parent_path();
    }

    struct Score {
        int occupied = 0;  // 建出来的占据格
        int hit = 0;       // 落在真值墙上的
        int near_hit = 0;      // 差 1 格以内命中
        int false_positive = 0;  // 落在真值空地上的
        int unknown = 0;   // 落在真值未知区域的（不计入好坏）
        int outside = 0;   // 落在真值图外的
    };

    // 建图会话：一个连接、一张地图、一个窗口
    class Session {
    public:
        bool open(const std::string& ip) {
            rosmaster::CarOptions options;
            options.connect_timeout = 5.0;
            options.tf_timeout = 2.0;
            car_ = std::make_unique<rosmaster::Car>(options);

            if (!car_->try_connect(ip)) {
                std::cerr << "连接 " << ip << " 失败：" << car_->last_error() << "\n";
                return false;
            }

            rosmaster::OdomPose pose{};
            for (int attempt = 0; attempt < 60; ++attempt) {
                if (car_->get_odom_pose(pose) == rosmaster::ResponseCode::Success) {
                    break;
                }
                std::this_thread::sleep_for(std::chrono::milliseconds(50));
            }
            if (car_->get_transform(rosmaster::FrameId::BaseLink, rosmaster::FrameId::LaserLink,
                                    base_from_laser_) != rosmaster::ResponseCode::Success) {
                std::cerr << "查雷达安装位姿失败：" << car_->last_error() << "\n";
                return false;
            }

            std::string error;
            view_ = rosmaster::MapView::create("开环建图", &error);
            if (!view_) {
                std::cout << "（没有窗口：" << error << "，照样继续）\n";
            }
            return true;
        }

        // 开环：按固定速度发 seconds 秒，同时把收到的每帧激光画进地图
        void pump(double seconds, double vx = 0.0, double vy = 0.0, double wz = 0.0) {
            const auto end = std::chrono::steady_clock::now() + std::chrono::duration<double>(seconds);
            auto last_command = std::chrono::steady_clock::now() - std::chrono::seconds(1);
            while (std::chrono::steady_clock::now() < end) {
                const bool moving = (vx != 0.0 || vy != 0.0 || wz != 0.0);
                if (moving && std::chrono::steady_clock::now() - last_command > std::chrono::milliseconds(100)) {
                    last_command = std::chrono::steady_clock::now();
                    (void)car_->send_vel_cmd(vx, vy, wz);  // 10 Hz 续命，绕过 0.5 秒看门狗
                }

                rosmaster::LaserFrame scan;
                if (car_->get_laser_frame(scan) == rosmaster::ResponseCode::Success) {
                    integrate(scan);
                    ++frames_;
                }
                if (view_) {
                    rosmaster::OdomPose pose{};
                    if (car_->get_odom_pose(pose) == rosmaster::ResponseCode::Success) {
                        view_->update(map_, marker_for(pose));
                    } else {
                        view_->update(map_);
                    }
                }
                std::this_thread::sleep_for(std::chrono::milliseconds(5));
            }
            (void)car_->send_vel_cmd(0.0, 0.0, 0.0);
        }

        void save(const std::string& name) {
            std::filesystem::create_directories(output_dir());
            const auto path = output_dir() / (name + ".yaml");
            std::string error;
            if (!map_.save(path, &error)) {
                std::cerr << "存盘失败：" << error << "\n";
            } else {
                std::cout << "  已存盘：" << path.filename().string() << "\n";
            }
        }

        // 每个场景都从一张干净的地图开始，否则数字会互相污染
        void reset() {
            map_ = rosmaster::GridMap(kWidth, kHeight, kResolution);
            frames_ = 0;
            if (view_) {
                view_->update(map_);
            }
        }

        rosmaster::OdomPose pose() const {
            rosmaster::OdomPose current{};
            (void)car_->get_odom_pose(current);
            return current;
        }

        void close() {
            if (car_) {
                car_->terminate();
            }
            if (view_) {
                view_->close();
            }
        }

        const rosmaster::GridMap& map() const { return map_; }
        std::int64_t frames() const { return frames_; }

    private:
        static std::filesystem::path output_dir() {
            return build_dir() / "testdata" / "out";
        }

        // 把 odom 里的位姿换算成栅格坐标（红点用；格心在 +0.5 处）
        static rosmaster::MapMarker marker_for(const rosmaster::OdomPose& pose) {
            rosmaster::MapMarker marker;
            marker.x = (pose.position.x - kMapOriginX) / kResolution - 0.5;
            marker.y = (pose.position.y - kMapOriginY) / kResolution - 0.5;
            return marker;
        }

        void integrate(const rosmaster::LaserFrame& scan) {
            rosmaster::OdomPose pose{};
            if (car_->get_odom_pose(pose) != rosmaster::ResponseCode::Success) {
                return;
            }
            const double c = std::cos(pose.yaw_rad);
            const double s = std::sin(pose.yaw_rad);

            // 一帧雷达要扫 scan_time 秒；最后一束最"新"，第 i 束比它早 (N-1-i)/N * scan_time
            const double beam_count = static_cast<double>(scan.ranges.size());
            const double spin_rate = g_deskew ? pose.angular_velocity.z : 0.0;

            for (std::size_t i = 0; i < scan.ranges.size(); ++i) {
                const double range = scan.ranges[i];
                if (!std::isfinite(range) || range < scan.range_min || range > scan.range_max) {
                    continue;
                }
                const double bearing = scan.angle_at(static_cast<int>(i));
                const rosmaster::Vector3 in_laser{range * std::cos(bearing), range * std::sin(bearing), 0.0};
                rosmaster::Vector3 in_base = base_from_laser_.apply(in_laser);

                if (spin_rate != 0.0) {
                    // 这一束比"现在"早了 age 秒，期间车又转了 spin_rate*age，
                    // 所以把点反向转回去，才算落在当前车体坐标系里
                    const double age = (beam_count - 1.0 - static_cast<double>(i)) / beam_count * scan.scan_time;
                    const double correction = -spin_rate * age;
                    const double cc = std::cos(correction);
                    const double cs = std::sin(correction);
                    const double x = in_base.x * cc - in_base.y * cs;
                    const double y = in_base.x * cs + in_base.y * cc;
                    in_base = rosmaster::Vector3{x, y, in_base.z};
                }

                const double wx = pose.position.x + in_base.x * c - in_base.y * s;
                const double wy = pose.position.y + in_base.x * s + in_base.y * c;

                const int steps = std::max(2, static_cast<int>(range / kResolution));
                for (int step = 1; step < steps; ++step) {
                    const double t = static_cast<double>(step) / static_cast<double>(steps);
                    int cx = 0;
                    int cy = 0;
                    if (to_cell(pose.position.x + (wx - pose.position.x) * t,
                                pose.position.y + (wy - pose.position.y) * t, cx, cy) &&
                        map_.get(cx, cy) != rosmaster::GridMap::OCCUPIED) {
                        map_.set(cx, cy, rosmaster::GridMap::FREE);
                    }
                }
                int cx = 0;
                int cy = 0;
                if (to_cell(wx, wy, cx, cy)) {
                    map_.set(cx, cy, rosmaster::GridMap::OCCUPIED);
                }
            }
        }

        static bool to_cell(double wx, double wy, int& cx, int& cy) {
            cx = static_cast<int>(std::floor((wx - kMapOriginX) / kResolution));
            cy = static_cast<int>(std::floor((wy - kMapOriginY) / kResolution));
            return cx >= 0 && cy >= 0 && cx < kWidth && cy < kHeight;
        }

        std::unique_ptr<rosmaster::Car> car_;
        rosmaster::GridMap map_{kWidth, kHeight, kResolution};
        std::unique_ptr<rosmaster::MapView> view_;
        rosmaster::Transform base_from_laser_{};
        std::int64_t frames_ = 0;
    };

    // 和真值图对比：只统计"建出来的占据格"落到了哪里
    Score score_against_truth(const rosmaster::GridMap& built, const rosmaster::GridMap& truth) {
        Score result;
        for (int y = 0; y < built.height(); ++y) {
            for (int x = 0; x < built.width(); ++x) {
                if (built.get(x, y) != rosmaster::GridMap::OCCUPIED) {
                    continue;
                }
                ++result.occupied;
                const double wx = kMapOriginX + (x + 0.5) * kResolution;
                const double wy = kMapOriginY + (y + 0.5) * kResolution;
                const int tx = static_cast<int>(std::floor((wx - kTruthOriginX) / truth.resolution()));
                const int ty = static_cast<int>(std::floor((wy - kTruthOriginY) / truth.resolution()));
                if (tx < 0 || ty < 0 || tx >= truth.width() || ty >= truth.height()) {
                    ++result.outside;
                    continue;
                }
                if (truth.get(tx, ty) == rosmaster::GridMap::OCCUPIED) {
                    ++result.hit;
                    continue;
                }
                if (truth.get(tx, ty) == rosmaster::GridMap::UNKNOWN) {
                    ++result.unknown;
                    continue;
                }
                // 差一格以内也算命中（0.05 m 的地图分辨率下，1 格已经很紧）
                bool neighbour = false;
                for (int dy = -1; dy <= 1 && !neighbour; ++dy) {
                    for (int dx = -1; dx <= 1; ++dx) {
                        const int ntx = tx + dx;
                        const int nty = ty + dy;
                        if (ntx < 0 || nty < 0 || ntx >= truth.width() || nty >= truth.height()) {
                            continue;
                        }
                        if (truth.get(ntx, nty) == rosmaster::GridMap::OCCUPIED) {
                            neighbour = true;
                            break;
                        }
                    }
                }
                if (neighbour) {
                    ++result.near_hit;
                } else {
                    ++result.false_positive;
                }
            }
        }
        return result;
    }

    void report(const std::string& name, const Session& session, const rosmaster::GridMap& truth) {
        const auto score = score_against_truth(session.map(), truth);
        const int judged = score.hit + score.near_hit + score.false_positive;
        const double precision = judged > 0 ? 100.0 * static_cast<double>(score.hit + score.near_hit) / judged : 0.0;
        std::cout << "  [" << name << "] 帧 " << session.frames() << "，占据 " << score.occupied << " 格"
                  << "（命中 " << score.hit << " / 差 1 格 " << score.near_hit << " / 误报 " << score.false_positive
                  << " / 未知区 " << score.unknown << " / 图外 " << score.outside << "），准确率 "
                  << precision << "%\n";
    }

    void run_scenario(const std::string& name, Session& session) {
        session.reset();
        const auto start = session.pose();
        std::cout << "场景：" << name << "（起点 " << start.position.x << ", " << start.position.y << "，偏航 "
                  << start.yaw_rad * 180.0 / kPi << "°）\n";

        if (name == "static") {
            session.pump(4.0);  // 原地不动：这是对照组，没有任何位姿变化
        } else if (name == "straight") {
            session.pump(4.0, 0.15, 0.0, 0.0);  // 直行约 0.6 m
        } else if (name == "turn") {
            session.pump(3.14, 0.0, 0.0, 0.5);  // 原地转 90°（快）
        } else if (name == "slowturn") {
            session.pump(15.7, 0.0, 0.0, 0.1);  // 同样转 90°，但慢 5 倍：验证"扫描拖影"
        } else if (name == "square") {
            for (int leg = 0; leg < 4; ++leg) {
                session.pump(2.0, 0.15, 0.0, 0.0);
                session.pump(3.14, 0.0, 0.0, 0.5);
            }
        } else if (name == "patrol") {
            session.pump(3.0, 0.15, 0.0, 0.0);
            session.pump(3.0, -0.15, 0.0, 0.0);
            session.pump(3.14, 0.0, 0.0, 0.5);
            session.pump(3.0, 0.15, 0.0, 0.0);
        } else {
            std::cerr << "未知场景：" << name << "\n";
            return;
        }

        session.pump(1.0);  // 停下来再多收几帧
        session.save("openloop_" + name);

        const auto end = session.pose();
        std::cout << "  终点 (" << end.position.x << ", " << end.position.y << ")，偏航 "
                  << end.yaw_rad * 180.0 / kPi << "°，位移 "
                  << std::hypot(end.position.x - start.position.x, end.position.y - start.position.y) << " m\n";
    }

} // namespace

int main(int argc, char** argv) {
    std::string ip = "192.168.143.129";
    std::string scenario = "all";
    for (int i = 1; i < argc; ++i) {
        const std::string argument = argv[i];
        if (argument == "--deskew") {
            g_deskew = true;
        } else if (argument == "static" || argument == "straight" || argument == "turn" || argument == "slowturn" ||
                   argument == "square" || argument == "patrol" || argument == "all") {
            scenario = argument;
        } else {
            ip = argument;
        }
    }
    if (g_deskew) {
        std::cout << "（启用去畸变：按 odom 的角速度把每束激光转回当前朝向）\n";
    }

    Session session;
    if (!session.open(ip)) {
        return 1;
    }

    // ---- 真值图：只在评分时用（建图过程完全没碰过它）
    rosmaster::GridMap truth(1, 1, 1.0);
    std::string truth_error;
    std::string truth_warning;
    const auto truth_path = build_dir() / "testdata" / "maze" / "maze_3_6x6.yaml";
    const bool have_truth = rosmaster::GridMap::load(truth_path, truth, &truth_error, &truth_warning);
    if (!have_truth) {
        std::cout << "（没有真值图，跳过评分：" << truth_error << "）\n";
    }

    std::vector<std::string> scenarios;
    if (scenario == "all") {
        scenarios = {"static", "straight", "turn", "square", "patrol"};
    } else {
        scenarios = {scenario};
    }

    for (const auto& name : scenarios) {
        run_scenario(name, session);
        if (have_truth) {
            report(name, session, truth);
        }
        session.pump(1.5);  // 停一下，让人看清这一轮的结果
    }

    // 窗口多留一会儿，让用户能看
    std::cout << "地图显示中，关闭窗口或等 20 秒结束\n";
    const auto until = std::chrono::steady_clock::now() + std::chrono::seconds(20);
    while (std::chrono::steady_clock::now() < until) {
        if (session.map().width() > 0) {
            session.pump(0.1);
        }
    }

    session.close();
    return 0;
}
