#pragma once

/*
 * 在这里定义了所有需要用到的帧数据类型
 * 1. OdomPose
 * 2. ImuFrame
 * 3. LaserFrame
 * 这三个均是数据类，所以并不会提供 select 来隔离抽象
 *
 * 每个帧都带两个时间：
 *   stamp       —— 消息头里的时间（仿真时间，单位秒）；不等于墙钟
 *   received_at —— 本机收到这一帧的时刻（std::chrono::steady_clock 换成的秒）
 * 判断数据新旧、给建图去重，用 received_at。
 */

#include <cmath>
#include <utility>
#include <vector>

#include "rosmaster/basicType.h"

namespace rosmaster {
    // 里程计帧
    struct OdomPose {
        // 基于里程计推算出的车距离启动位置的距离
        Vector3 position{};

        // 车头偏航角（单位：弧度），0 表示朝向 odom 坐标系 +X 轴
        double yaw_rad = 0.;

        // 线速度与角速度。与 ROS geometry_msgs/Twist、Pose 字段语义对齐，
        // 未使用的分量 vz, wx, wy 恒为 0
        Vector3 linear_velocity{};
        Vector3 angular_velocity{};

        double stamp = 0.;
        double received_at = 0.;

        static constexpr FrameId frame_id = FrameId::Odom;

        OdomPose() = default;
        OdomPose(const Vector3& position,
                 double yaw_rad,
                 const Vector3& linear_velocity,
                 const Vector3& angular_velocity,
                 double stamp = 0.,
                 double received_at = 0.)
            : position(position),
              yaw_rad(yaw_rad),
              linear_velocity(linear_velocity),
              angular_velocity(angular_velocity),
              stamp(stamp),
              received_at(received_at) {}
    };

    // 惯性计的帧数据
    struct ImuFrame {
        // 姿态四元数（imu_link 坐标系；由远端 madgwick 滤波器估计，不是原始陀螺积分）
        Quat orientation{};

        // 三轴角速度 (x, y, z)（单位：rad/s）
        Vector3 angular_velocity{};

        // 三轴线加速度 (x, y, z)（单位：m/s²，包含重力加速度）
        Vector3 linear_acceleration{};

        double stamp = 0.;
        double received_at = 0.;

        static constexpr FrameId frame_id = FrameId::ImuLink;

        ImuFrame() = default;
        ImuFrame(const Quat& orientation,
                 const Vector3& angular_velocity,
                 const Vector3& linear_acceleration,
                 double stamp = 0.,
                 double received_at = 0.)
            : orientation(orientation),
              angular_velocity(angular_velocity),
              linear_acceleration(linear_acceleration),
              stamp(stamp),
              received_at(received_at) {}
    };

    // 激光扫描的帧
    struct LaserFrame {
        // 激光束测距列表（单位：米）；inf 表示无回波
        std::vector<double> ranges{};

        // 起始束（第 0 束）与终止束的角度（单位：弧度）
        double angle_min = 0.;
        double angle_max = 0.;

        // 相邻两束激光的角度间隔（单位：弧度）
        double angle_increment = 0.;

        // 传感器有效量程下限与上限（单位：米）
        double range_min = 0.;
        double range_max = 0.;

        // 转一圈所需时间、相邻两束的时间间隔（单位：秒）
        double scan_time = 0.;
        double time_increment = 0.;

        double stamp = 0.;
        double received_at = 0.;

        static constexpr FrameId frame_id = FrameId::LaserLink;

        LaserFrame() = default;
        LaserFrame(std::vector<double> scan_ranges,
                   double angle_min,
                   double angle_max,
                   double angle_increment,
                   double range_min,
                   double range_max,
                   double scan_time = 0.,
                   double time_increment = 0.,
                   double stamp = 0.,
                   double received_at = 0.)
            : ranges(std::move(scan_ranges)),
              angle_min(angle_min),
              angle_max(angle_max),
              angle_increment(angle_increment),
              range_min(range_min),
              range_max(range_max),
              scan_time(scan_time),
              time_increment(time_increment),
              stamp(stamp),
              received_at(received_at) {}

        // 第 i 束在雷达自身坐标系下的角度（弧度）
        double angle_at(std::size_t index) const { return angle_min + static_cast<double>(index) * angle_increment; }
    };
} // namespace rosmaster
