#pragma once

/*
 * rosbridge v2 协议的编解码（私有）。
 *
 * 只覆盖本库用到的部分：
 *   subscribe / advertise / publish（+ 阶段 2 的 call_service）
 *
 * 发送用 nlohmann::json 拼；接收必须先过 sanitize()，因为 rosbridge 会把
 * inf/nan 原样写成 Infinity / NaN 字面量——那不是合法 JSON，nlohmann 会抛。
 */

#include <cstdint>
#include <nlohmann/json.hpp>
#include <string>
#include <string_view>

#include "rosmaster/frameType.h"

namespace rosmaster {
    namespace detail {

        // 线上消息类型名
        constexpr const char* kScanType = "sensor_msgs/msg/LaserScan";
        constexpr const char* kOdomType = "nav_msgs/msg/Odometry";
        constexpr const char* kImuType = "sensor_msgs/msg/Imu";
        constexpr const char* kTwistType = "geometry_msgs/msg/Twist";
        constexpr const char* kTfServiceType = "yahboom_rosmaster_tf/srv/LookupTransform";

        /*
         * 把非法 JSON 字面量换成合法的：
         *   -Infinity -> -1e308
         *   Infinity  ->  1e308
         *   NaN       ->  null
         * 只处理字符串外的部分（错误文本里出现 "NaN" 不能改）。
         */
        std::string sanitize(std::string_view wire);

        // 生成一个进程内唯一的消息 id，形如 "sub3"
        std::string next_id(const char* prefix);

        std::string make_subscribe(const std::string& id,
                                   const std::string& topic,
                                   const std::string& type,
                                   int queue_length);

        std::string make_advertise(const std::string& id,
                                   const std::string& topic,
                                   const std::string& type);

        std::string make_publish_twist(const std::string& topic, double vx, double vy, double wz);

        // 组一条 call_service；stamp 固定 {0,0}，表示"要最新变换"
        std::string make_call_service(const std::string& id,
                                      const std::string& service,
                                      const std::string& type,
                                      FrameId target,
                                      FrameId source);

        // 解析三个通道的 msg 字段。字段缺失按默认值处理，结构不对才返回 false。
        bool parse_laser_scan(const nlohmann::json& msg, double received_at, LaserFrame& out);
        bool parse_imu(const nlohmann::json& msg, double received_at, ImuFrame& out);
        bool parse_odom(const nlohmann::json& msg, double received_at, OdomPose& out);

        /*
         * 解析 /lookup_transform 的整条回包（含 op/service/result/values）。
         * 失败时把中文原因写进 *error。
         *
         * 规矩（PLAN §2.2）：只认 values.success；values 可能是字符串（服务不存在）；
         * 成功时校验 header.frame_id / child_frame_id 的方向。
         */
        bool parse_transform_response(const std::string& wire,
                                      FrameId target,
                                      FrameId source,
                                      Transform& out,
                                      std::string* error);

    } // namespace detail
} // namespace rosmaster
