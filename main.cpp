#include <chrono>
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "Decision.h"
#include "Map_model.h"
#include "RobotTuning.h"
#include "Sensor.h"
#include <rosmaster/car.h>
#include <rosmaster/mapView.h>

namespace {

// 将世界坐标离散化为二维栅格下标，同时判定是否落在地图内。
bool world_to_cell(double world_x, double world_y,
                   double origin_x, double origin_y,
                   int& cell_x, int& cell_y) {
    cell_x = static_cast<int>(std::floor((world_x - origin_x) / ROBOT_MAP_RESOLUTION_M));
    cell_y = static_cast<int>(std::floor((world_y - origin_y) / ROBOT_MAP_RESOLUTION_M));
    return cell_x >= 0 && cell_x < ROBOT_MAP_SIZE_CELLS &&
           cell_y >= 0 && cell_y < ROBOT_MAP_SIZE_CELLS;
}

bool set_local_cell(Environmental_map& map, int x, int y, int state) {
    if (x < 0 || x >= ROBOT_MAP_SIZE_CELLS ||
        y < 0 || y >= ROBOT_MAP_SIZE_CELLS) {
        return false;
    } 
    map.input_data(x, y, state);
    return true;
}

// 把全周雷达回波转换到里程计坐标系，再用射线更新二维占据栅格。
void trace_scan(Environmental_map& map,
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
        const bool has_return = std::isfinite(range) &&
                                range >= scan.range_min && range <= scan.range_max;
        const bool no_return = std::isinf(range) && range > 0.0 &&
                               std::isfinite(scan.range_max) &&
                               scan.range_max >= scan.range_min;
        if (!has_return && !no_return) {
            continue;
        }

        // 有效回波在实测位置结束；+inf 表示量程内无回波，只把到最大量程的射线标为空闲。
        const double ray_length = has_return ? range : scan.range_max;
        const double angle = scan.angle_at(i);
        const rosmaster::Vector3 point_laser{
            ray_length * std::cos(angle), ray_length * std::sin(angle), 0.0};
        const rosmaster::Vector3 point_base = laser_to_base.apply(point_laser);
        const double world_x = pose.position.x + cos_yaw * point_base.x - sin_yaw * point_base.y;
        const double world_y = pose.position.y + sin_yaw * point_base.x + cos_yaw * point_base.y;

        const double end_cell_x = (world_x - origin_x) / ROBOT_MAP_RESOLUTION_M;
        const double end_cell_y = (world_y - origin_y) / ROBOT_MAP_RESOLUTION_M;
        const bool endpoint_in_map = end_cell_x >= 0.0 &&
            end_cell_x < ROBOT_MAP_SIZE_CELLS && end_cell_y >= 0.0 &&
            end_cell_y < ROBOT_MAP_SIZE_CELLS;

        // 雷达最大量程大于当前局部地图半径。把越界射线裁剪到地图边缘，
        // 否则整束数据会被丢弃，地图边缘附近长期保持未知。
        double clip_fraction = 1.0;
        const auto clip_axis = [&](double start, double end) {
            const double delta = end - start;
            if (delta < 0.0)
                clip_fraction = std::min(clip_fraction, (0.0 - start) / delta);
            else if (delta > 0.0)
                clip_fraction = std::min(clip_fraction,
                    (ROBOT_MAP_SIZE_CELLS - 1.0 - start) / delta);
        };
        clip_axis(robot_x, end_cell_x);
        clip_axis(robot_y, end_cell_y);
        clip_fraction = std::clamp(clip_fraction, 0.0, 1.0);
        const int end_x = std::clamp(static_cast<int>(std::lround(
            robot_x + (end_cell_x - robot_x) * clip_fraction)),
            0, ROBOT_MAP_SIZE_CELLS - 1);
        const int end_y = std::clamp(static_cast<int>(std::lround(
            robot_y + (end_cell_y - robot_y) * clip_fraction)),
            0, ROBOT_MAP_SIZE_CELLS - 1);

        // Bresenham 直线遍历：用整数误差项逐格推进，沿途清空，地图内回波端点标为占据。
        int x = robot_x;
        int y = robot_y;
        const int dx = std::abs(end_x - robot_x);
        const int sx = robot_x < end_x ? 1 : -1;
        const int dy = -std::abs(end_y - robot_y);
        const int sy = robot_y < end_y ? 1 : -1;
        int error = dx + dy;

        while (x != end_x || y != end_y) {
            set_local_cell(map, x, y, 2);  // 空闲格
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
        if (has_return && endpoint_in_map)
            set_local_cell(map, end_x, end_y, 1);  // 地图内有效回波
        else
            set_local_cell(map, end_x, end_y, 2);  // 无回波端点或裁剪后的边界格
    }
}

// 顺序遍历二维栅格，将内部枚举值映射为可视化状态，耗时 O(宽×高)。
void copy_local_map(Environmental_map& local_map, rosmaster::GridMap& display_map) {
    for (int y = 0; y < ROBOT_MAP_SIZE_CELLS; ++y) {
        for (int x = 0; x < ROBOT_MAP_SIZE_CELLS; ++x) {
            const int state = local_map.Read_state(x, y);
            const auto value = state == 1 ? rosmaster::GridMap::OCCUPIED
                             : state == 2 ? rosmaster::GridMap::FREE
                                          : rosmaster::GridMap::UNKNOWN;
            display_map.set(x, y, value);
        }
    }
}

std::vector<RADAR> scan_points_in_base(const rosmaster::LaserFrame& scan,
                                       const rosmaster::Transform& laser_to_base) {
    // 用动态顺序表保存有效扫描点，预留整帧容量以减少扩容。
    std::vector<RADAR> points;
    points.reserve(scan.ranges.size());
    for (std::size_t i = 0; i < scan.ranges.size(); ++i) {
        const double range = scan.ranges[i];
        // 正无穷表示量程内无回波，用最大量程参与净空统计，保留该束的覆盖信息。
        const double measured_range = std::isinf(range) && range > 0.0
            ? scan.range_max : range;
        if (!std::isfinite(measured_range) || measured_range < scan.range_min ||
            measured_range > scan.range_max) {
            continue;
        }

        const double angle = scan.angle_at(i);
        const rosmaster::Vector3 point_laser{
            measured_range * std::cos(angle), measured_range * std::sin(angle), 0.0};
        const rosmaster::Vector3 point_base = laser_to_base.apply(point_laser);
        points.push_back(RADAR{static_cast<float>(point_base.x),
                               static_cast<float>(point_base.y)});
    }
    return points;
}

bool get_first_data(rosmaster::Car& car,
                    rosmaster::OdomPose& pose,
                    rosmaster::LaserFrame& scan) {
    for (int attempt = 0; attempt < ROBOT_INITIAL_DATA_WAIT_ATTEMPTS; ++attempt) {
        const bool got_pose = car.get_odom_pose(pose) == rosmaster::ResponseCode::Success;
        const bool got_scan = car.get_laser_frame(scan) == rosmaster::ResponseCode::Success;
        if (got_pose && got_scan) {
            return true;
        }
        std::this_thread::sleep_for(
            std::chrono::milliseconds(ROBOT_INITIAL_DATA_WAIT_MS));
    }
    return false;
}

double steady_seconds_now() {
    return std::chrono::duration<double>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
}

}  // namespace

int main(int argc, char** argv) {
    const std::string ip = argc > 1 ? argv[1] : "192.168.50.244";

#ifdef _WIN32
    std::system("chcp 65001");
#endif

    std::string view_error;
    auto view = rosmaster::MapView::create("ROSMASTER 连续避障建图", &view_error);
    if (!view) {
        std::cerr << "创建地图窗口失败：" << view_error << '\n';
        return 1;
    }

    rosmaster::Car car;
    if (!car.try_connect(ip)) {
        std::cerr << "连接失败：" << car.last_error() << '\n';
        return 1;
    }

    rosmaster::OdomPose start_pose{};
    rosmaster::LaserFrame latest_scan{};
    if (!get_first_data(car, start_pose, latest_scan)) {
        std::cerr << "2 秒内未能同时收到 /odom 和 /scan：" << car.last_error() << '\n';
        car.stop();
        car.terminate();
        return 1;
    }

    rosmaster::Transform laser_to_base;
    if (car.get_transform(rosmaster::FrameId::BaseLink,
                          rosmaster::FrameId::LaserLink,
                          laser_to_base) != rosmaster::ResponseCode::Success) {
        std::cerr << "查询雷达到车体的坐标变换失败：" << car.last_error() << '\n';
        car.stop();
        car.terminate();
        return 1;
    }

    Environmental_map local_map(ROBOT_MAP_SIZE_CELLS, ROBOT_MAP_SIZE_CELLS);
    rosmaster::GridMap display_map(ROBOT_MAP_SIZE_CELLS, ROBOT_MAP_SIZE_CELLS,
                                  ROBOT_MAP_RESOLUTION_M);
    const double map_half_size = ROBOT_MAP_SIZE_CELLS * ROBOT_MAP_RESOLUTION_M / 2.0;
    const double origin_x = start_pose.position.x - map_half_size;
    const double origin_y = start_pose.position.y - map_half_size;

    Decision_tree decision;
    double last_scan_time = latest_scan.received_at;
    double last_status_time = 0.0;
    TREE_ITEM last_action = NO_MEAN;
    auto next_control = std::chrono::steady_clock::now();

    std::cout << "连续避障已启动：控制频率约 10 Hz，关闭地图窗口即可停车退出。\n";
    std::cout << car.diagnose_text();

    // 周期性处理传感器数据、新帧建图和避障决策，再续发底盘速度指令。
    while (view->is_open()) {
        next_control += std::chrono::milliseconds(ROBOT_CONTROL_PERIOD_MS);

        rosmaster::OdomPose pose{};
        if (car.get_odom_pose(pose) != rosmaster::ResponseCode::Success) {
            car.stop();
            std::cerr << "里程计数据不可用，停止控制。\n";
            break;
        }
        if (steady_seconds_now() - pose.received_at > ROBOT_MAX_SENSOR_AGE_S) {
            car.stop();
            std::cerr << "里程计超过 0.5 秒未更新，停止控制。\n";
            break;
        }

        rosmaster::LaserFrame new_scan{};
        const auto scan_result = car.get_laser_frame(new_scan);
        const bool has_new_scan = scan_result == rosmaster::ResponseCode::Success;
        if (has_new_scan) {
            latest_scan = std::move(new_scan);
            last_scan_time = latest_scan.received_at;

            trace_scan(local_map, latest_scan, pose, laser_to_base, origin_x, origin_y);
            copy_local_map(local_map, display_map);

            rosmaster::MapMarker marker;
            int marker_x = 0;
            int marker_y = 0;
            if (world_to_cell(pose.position.x, pose.position.y, origin_x, origin_y,
                              marker_x, marker_y)) {
                marker.x = marker_x;
                marker.y = marker_y;
            }
            view->update(display_map, marker);
        } else if (scan_result == rosmaster::ResponseCode::LossConnection || !car.is_connected()) {
            car.stop();
            std::cerr << "激光雷达连接中断：" << car.last_error() << '\n';
            break;
        }

        const double scan_age = steady_seconds_now() - last_scan_time;
        if (scan_age > ROBOT_MAX_SENSOR_AGE_S) {
            car.stop();
            std::cerr << "激光数据超过 0.5 秒未更新，已停车等待；当前数据诊断：\n"
                      << car.diagnose_text();
            break;
        }

        int robot_x = 0;
        int robot_y = 0;
        if (!world_to_cell(pose.position.x, pose.position.y,
                           origin_x, origin_y, robot_x, robot_y)) {
            car.stop();
            std::cerr << "小车已驶出本地地图范围，停止控制。\n";
            break;
        }

        const auto points = scan_points_in_base(latest_scan, laser_to_base);
        const ObstacleClearance clearance = decision.Measure_clearance(points);
        const TREE_ITEM action = decision.Make_decision(
            local_map, robot_x, robot_y,
            pose.position.x, pose.position.y, pose.yaw_rad,
            clearance, has_new_scan, ROBOT_MAP_RESOLUTION_M);
        const VelocityCommand command = decision.Command_for(action);
        if (car.send_vel_cmd(command.vx, command.vy, command.wz) !=
            rosmaster::ResponseCode::Success) {
            car.stop();
            std::cerr << "速度指令发送失败：" << car.last_error() << '\n';
            break;
        }

        if (action != last_action ||
            steady_seconds_now() - last_status_time >= ROBOT_STATUS_LOG_INTERVAL_S) {
            const char* action_text = action == FORWARD ? "前进"
                                    : action == TURN_LEFT ? "左转"
                                    : action == TURN_RIGHT ? "右转"
                                    : action == BACKWARD ? "倒车" : "停车";
            std::cout << "决策：" << action_text
                      << " | 前/左/右/后最近障碍："
                      << clearance.front << " / " << clearance.left << " / "
                      << clearance.right << " / " << clearance.rear << " m\n";
            last_action = action;
            last_status_time = steady_seconds_now();
        }

        std::this_thread::sleep_until(next_control);
    }

    car.stop();
    car.terminate();
    view->close();
    return 0;
}

/* 暂时停用原来的本地测试入口：
#include "test.h"
int main(void) {
    test_init();
    while (1) test_loop();
    return 0;
}
*/
