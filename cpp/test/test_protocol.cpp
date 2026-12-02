#include "check.h"

#include <cmath>
#include <string>

#include "protocol.h"

using namespace rosmaster;
using namespace rosmaster::detail;

// 严格 C++17 下 M_PI 不保证存在
constexpr double kPi = 3.14159265358979323846;

int main() {
    // ------------------------------------------------------------ sanitize
    CHECK(sanitize(R"({"a":Infinity})") == R"({"a":1e308})");
    CHECK(sanitize(R"({"a":-Infinity})") == R"({"a":-1e308})");
    CHECK(sanitize(R"({"a":NaN})") == R"({"a":null})");
    CHECK(sanitize(R"({"r":[1.0,Infinity,-Infinity,NaN]})") == R"({"r":[1.0,1e308,-1e308,null]})");

    // 字符串内部不能动
    CHECK(sanitize(R"({"e":"Infinity and NaN"})") == R"({"e":"Infinity and NaN"})");
    // 转义引号之后仍然在字符串里
    CHECK(sanitize(R"({"e":"a\"NaN\"b"})") == R"({"e":"a\"NaN\"b"})");
    // 合法 JSON 原样返回
    CHECK(sanitize(R"({"a":1.5,"b":"ok"})") == R"({"a":1.5,"b":"ok"})");

    // ------------------------------------------------------------------ id
    const std::string first = next_id("sub");
    const std::string second = next_id("sub");
    CHECK(first != second);
    CHECK(first.rfind("sub", 0) == 0);

    // ------------------------------------------------------- 发送帧的结构
    {
        const auto document = nlohmann::json::parse(
            make_subscribe("sub1", "/scan", kScanType, 10));
        CHECK(document["op"] == "subscribe");
        CHECK(document["id"] == "sub1");
        CHECK(document["topic"] == "/scan");
        CHECK(document["type"] == "sensor_msgs/msg/LaserScan");
        CHECK(document["queue_length"] == 10);
    }
    {
        const auto document = nlohmann::json::parse(
            make_advertise("pub1", "/cmd_vel", kTwistType));
        CHECK(document["op"] == "advertise");
        CHECK(document["topic"] == "/cmd_vel");
        CHECK(document["type"] == "geometry_msgs/msg/Twist");
    }
    {
        const auto document = nlohmann::json::parse(
            make_publish_twist("/cmd_vel", 0.2, -0.1, 0.5));
        CHECK(document["op"] == "publish");
        CHECK(document["topic"] == "/cmd_vel");
        CHECK(test::close(document["msg"]["linear"]["x"].get<double>(), 0.2));
        CHECK(test::close(document["msg"]["linear"]["y"].get<double>(), -0.1));
        CHECK(test::close(document["msg"]["linear"]["z"].get<double>(), 0.0));
        CHECK(test::close(document["msg"]["angular"]["z"].get<double>(), 0.5));
        CHECK(test::close(document["msg"]["angular"]["x"].get<double>(), 0.0));
    }

    // ------------------------------------------------------------ parse_odom
    {
        // 结构照抄实测回包
        const char* raw = R"({
          "header":{"stamp":{"sec":588,"nanosec":714000000},"frame_id":"odom"},
          "child_frame_id":"base_footprint",
          "pose":{"pose":{"position":{"x":1.5,"y":-2.0,"z":0.0},
                          "orientation":{"x":0.0,"y":0.0,"z":0.7071067811865476,"w":0.7071067811865476},
                          "covariance":[]},
                  "covariance":[0.001]},
          "twist":{"twist":{"linear":{"x":0.1,"y":0.0,"z":0.0},
                            "angular":{"x":0.0,"y":0.0,"z":0.2}},
                   "covariance":[0.0001]}})";
        OdomPose pose;
        CHECK(parse_odom(nlohmann::json::parse(raw), 7.0, pose));
        CHECK(test::close(pose.position.x, 1.5));
        CHECK(test::close(pose.position.y, -2.0));
        CHECK(test::close(pose.yaw_rad, kPi / 2., 1e-9));
        CHECK(test::close(pose.linear_velocity.x, 0.1));
        CHECK(test::close(pose.angular_velocity.z, 0.2));
        CHECK(test::close(pose.stamp, 588.714, 1e-9));
        CHECK(test::close(pose.received_at, 7.0));
    }

    // --------------------------------------------------------- parse_laser
    {
        // 真实帧里 ranges 带 inf，线上是 Infinity 字面量；这里走完整的清洗+解析
        const char* raw = R"({"header":{"stamp":{"sec":1,"nanosec":500000000},"frame_id":"laser_link"},
          "angle_min":-3.14159,"angle_max":3.14159,"angle_increment":0.0058,
          "range_min":0.05,"range_max":12.0,"scan_time":0.134,"time_increment":0.0,
          "ranges":[1.5,Infinity,null,3.0]})";
        LaserFrame frame;
        CHECK(parse_laser_scan(nlohmann::json::parse(sanitize(raw)), 2.0, frame));
        CHECK(frame.ranges.size() == 4);
        CHECK(test::close(frame.ranges[0], 1.5));
        CHECK(std::isinf(frame.ranges[1]) && frame.ranges[1] > 0.);
        CHECK(std::isnan(frame.ranges[2]));
        CHECK(test::close(frame.ranges[3], 3.0));
        CHECK(test::close(frame.angle_at(2), -3.14159 + 2 * 0.0058, 1e-12));
        CHECK(test::close(frame.stamp, 1.5, 1e-9));
        CHECK(test::close(frame.received_at, 2.0));
    }

    // ----------------------------------------------------------- parse_imu
    {
        const char* raw = R"({"header":{"stamp":{"sec":2,"nanosec":0},"frame_id":"imu_link"},
          "orientation":{"x":-0.9996,"y":0.0245,"z":0.0003,"w":-0.0093},
          "angular_velocity":{"x":-0.011,"y":0.006,"z":-0.005},
          "linear_acceleration":{"x":-0.018,"y":0.191,"z":-9.923},
          "orientation_covariance":[0,0,0,0,0,0,0,0,0]})";
        ImuFrame frame;
        CHECK(parse_imu(nlohmann::json::parse(raw), 3.0, frame));
        CHECK(test::close(frame.orientation.x, -0.9996));
        CHECK(test::close(frame.angular_velocity.z, -0.005));
        CHECK(test::close(frame.linear_acceleration.z, -9.923));
        CHECK(test::close(frame.stamp, 2.0));
    }

    // ------------------------------------------------------------ 结构异常
    {
        OdomPose pose;
        CHECK(!parse_odom(nlohmann::json::parse(R"({"header":{}})"), 0., pose));
        LaserFrame frame;
        CHECK(!parse_laser_scan(nlohmann::json::parse(R"({"angle_min":0})"), 0., frame));
    }

    // ------------------------------------------------------ call_service 请求
    {
        const auto document = nlohmann::json::parse(make_call_service(
            "tf1", "/lookup_transform", kTfServiceType, FrameId::BaseLink, FrameId::LaserLink));
        CHECK(document["op"] == "call_service");
        CHECK(document["id"] == "tf1");
        CHECK(document["service"] == "/lookup_transform");
        CHECK(document["type"] == "yahboom_rosmaster_tf/srv/LookupTransform");
        CHECK(document["args"]["target_frame"] == "base_link");
        CHECK(document["args"]["source_frame"] == "laser_link");
        CHECK(document["args"]["stamp"]["sec"] == 0);
        CHECK(document["args"]["stamp"]["nanosec"] == 0);
    }

    // ----------------------------------------------- tf 回包（PLAN §2.2 原文）
    {
        const char* raw =
            R"({"op":"service_response","service":"\/lookup_transform","values":{"success":true,"error_code":0,"error":"","transform":{"header":{"stamp":{"sec":0,"nanosec":0},"frame_id":"base_link"},"child_frame_id":"laser_link","transform":{"translation":{"x":0.043,"y":0.0,"z":0.11},"rotation":{"x":0.0,"y":0.0,"z":1.0,"w":6.123233995736766e-17}}}},"result":true,"id":"tf_ok"})";
        Transform tf;
        std::string error;
        CHECK(parse_transform_response(raw, FrameId::BaseLink, FrameId::LaserLink, tf, &error));
        CHECK(test::close(tf.translation.x, 0.043));
        CHECK(test::close(tf.translation.y, 0.0));
        CHECK(test::close(tf.translation.z, 0.11));
        CHECK(test::close(tf.rotation.z, 1.0));
        CHECK(test::close(tf.rotation.w, 6.123233995736766e-17, 1e-30));
        CHECK(test::close(tf.stamp, 0.0));

        // 方向反了：必须拒绝，而不是把逆变换当正变换用
        Transform wrong;
        std::string wrong_error;
        CHECK(!parse_transform_response(raw, FrameId::LaserLink, FrameId::BaseLink, wrong, &wrong_error));
        CHECK(wrong_error.find("方向不对") != std::string::npos);
    }
    {
        // values.success=false：TF 还没起来 / 帧名非法
        const char* raw =
            R"({"op":"service_response","service":"\/lookup_transform","values":{"success":false,"error_code":1,"error":"Allowed frames: base_footprint, base_link, imu_link, laser_link, odom","transform":{"header":{"stamp":{"sec":0,"nanosec":0},"frame_id":""},"child_frame_id":"","transform":{"translation":{"x":0.0,"y":0.0,"z":0.0},"rotation":{"x":0.0,"y":0.0,"z":0.0,"w":1.0}}}},"result":true,"id":"tf_bad"})";
        Transform tf;
        std::string error;
        CHECK(!parse_transform_response(raw, FrameId::BaseLink, FrameId::LaserLink, tf, &error));
        CHECK(error.find("Allowed frames") != std::string::npos);
        CHECK(error.find("error_code=1") != std::string::npos);
    }
    {
        // 服务不存在：result=false 且 values 是字符串（PLAN §2.3）
        const char* raw =
            R"({"op":"service_response","service":"\/lookup_transform","values":"Service \/lookup_transform does not exist","result":false,"id":"x"})";
        Transform tf;
        std::string error;
        CHECK(!parse_transform_response(raw, FrameId::BaseLink, FrameId::LaserLink, tf, &error));
        CHECK(error.find("does not exist") != std::string::npos);
    }
    {
        // values 缺 success 字段：按失败处理，不默认成功
        const char* raw = R"({"op":"service_response","result":true,"values":{},"id":"x"})";
        Transform tf;
        std::string error;
        CHECK(!parse_transform_response(raw, FrameId::BaseLink, FrameId::LaserLink, tf, &error));
    }

    return test::report("test_protocol");
}
