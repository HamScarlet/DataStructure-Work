#include "protocol.h"

#include <atomic>
#include <cmath>
#include <limits>

namespace rosmaster {
    namespace detail {

        namespace {
            // 读一个数字字段；缺失、null 或类型不对都给默认值
            double num(const nlohmann::json& object, const char* key, double fallback = 0.0) {
                if (!object.is_object()) {
                    return fallback;
                }
                const auto it = object.find(key);
                if (it == object.end() || !it->is_number()) {
                    return fallback;
                }
                const double value = it->get<double>();
                // sanitize() 把 Infinity 换成了 ±1e308，这里还原
                if (value >= 1e308) {
                    return std::numeric_limits<double>::infinity();
                }
                if (value <= -1e308) {
                    return -std::numeric_limits<double>::infinity();
                }
                return value;
            }

            Vector3 vec3(const nlohmann::json& object) {
                return Vector3(num(object, "x"), num(object, "y"), num(object, "z"));
            }

            Quat quat(const nlohmann::json& object) {
                return Quat(num(object, "x"), num(object, "y"), num(object, "z"), num(object, "w", 1.0));
            }

            // header.stamp 是 ROS 2 风格 {sec, nanosec}；兼容 ROS 1 的 secs/nsecs
            double stamp_seconds(const nlohmann::json& header) {
                if (!header.is_object()) {
                    return 0.0;
                }
                const auto it = header.find("stamp");
                if (it == header.end() || !it->is_object()) {
                    return 0.0;
                }
                const double sec = num(*it, it->contains("sec") ? "sec" : "secs");
                const double nanosec = num(*it, it->contains("nanosec") ? "nanosec" : "nsecs");
                return sec + nanosec * 1e-9;
            }

            // 数组元素：数字原样（还原 ±1e308 → ±inf），null/其它 → NaN
            double elem(const nlohmann::json& value) {
                if (!value.is_number()) {
                    return std::numeric_limits<double>::quiet_NaN();
                }
                const double number = value.get<double>();
                if (number >= 1e308) {
                    return std::numeric_limits<double>::infinity();
                }
                if (number <= -1e308) {
                    return -std::numeric_limits<double>::infinity();
                }
                return number;
            }
        } // namespace

        std::string sanitize(std::string_view wire) {
            std::string out;
            out.reserve(wire.size());

            bool in_string = false;
            bool escaped = false;
            for (std::size_t i = 0; i < wire.size();) {
                const char c = wire[i];
                if (in_string) {
                    out.push_back(c);
                    if (escaped) {
                        escaped = false;
                    } else if (c == '\\') {
                        escaped = true;
                    } else if (c == '"') {
                        in_string = false;
                    }
                    ++i;
                    continue;
                }
                if (c == '"') {
                    in_string = true;
                    out.push_back(c);
                    ++i;
                    continue;
                }
                if (wire.compare(i, 9, "-Infinity") == 0) {
                    out += "-1e308";
                    i += 9;
                    continue;
                }
                if (wire.compare(i, 8, "Infinity") == 0) {
                    out += "1e308";
                    i += 8;
                    continue;
                }
                if (wire.compare(i, 3, "NaN") == 0) {
                    out += "null";
                    i += 3;
                    continue;
                }
                out.push_back(c);
                ++i;
            }
            return out;
        }

        std::string next_id(const char* prefix) {
            static std::atomic<std::uint64_t> counter{0};
            return std::string(prefix) + std::to_string(++counter);
        }

        std::string make_subscribe(const std::string& id,
                                   const std::string& topic,
                                   const std::string& type,
                                   int queue_length) {
            nlohmann::json document;
            document["op"] = "subscribe";
            document["id"] = id;
            document["topic"] = topic;
            document["type"] = type;
            document["queue_length"] = queue_length;
            return document.dump();
        }

        std::string make_advertise(const std::string& id,
                                   const std::string& topic,
                                   const std::string& type) {
            nlohmann::json document;
            document["op"] = "advertise";
            document["id"] = id;
            document["topic"] = topic;
            document["type"] = type;
            return document.dump();
        }

        std::string make_publish_twist(const std::string& topic, double vx, double vy, double wz) {
            nlohmann::json message;
            message["linear"] = {{"x", vx}, {"y", vy}, {"z", 0.0}};
            message["angular"] = {{"x", 0.0}, {"y", 0.0}, {"z", wz}};

            nlohmann::json document;
            document["op"] = "publish";
            document["topic"] = topic;
            document["msg"] = std::move(message);
            return document.dump();
        }

        std::string make_call_service(const std::string& id,
                                      const std::string& service,
                                      const std::string& type,
                                      FrameId target,
                                      FrameId source) {
            nlohmann::json args;
            args["target_frame"] = to_string(target);
            args["source_frame"] = to_string(source);
            args["stamp"] = {{"sec", 0}, {"nanosec", 0}};

            nlohmann::json document;
            document["op"] = "call_service";
            document["id"] = id;
            document["service"] = service;
            document["type"] = type;
            document["args"] = std::move(args);
            return document.dump();
        }

        bool parse_transform_response(const std::string& wire,
                                      FrameId target,
                                      FrameId source,
                                      Transform& out,
                                      std::string* error) {
            const auto fail = [error](std::string text) {
                if (error != nullptr) {
                    *error = std::move(text);
                }
                return false;
            };

            const nlohmann::json document = nlohmann::json::parse(sanitize(wire), nullptr, false);
            if (document.is_discarded() || !document.is_object()) {
                return fail("坐标变换回包不是合法 JSON");
            }

            const auto result_it = document.find("result");
            const bool call_ok = result_it != document.end() && result_it->is_boolean() && result_it->get<bool>();
            const auto values_it = document.find("values");

            if (!call_ok) {
                // 服务不存在 / 调用失败时 values 是字符串
                if (values_it != document.end() && values_it->is_string()) {
                    return fail("坐标变换服务调用失败：" + values_it->get<std::string>());
                }
                return fail("坐标变换服务调用失败（result=false）");
            }
            if (values_it == document.end() || !values_it->is_object()) {
                return fail("坐标变换回包缺少 values 对象");
            }

            const auto& values = *values_it;
            const auto success_it = values.find("success");
            if (success_it == values.end() || !success_it->is_boolean() || !success_it->get<bool>()) {
                std::string message = "坐标变换查询失败";
                const auto error_it = values.find("error");
                if (error_it != values.end() && error_it->is_string() && !error_it->get<std::string>().empty()) {
                    message += "：" + error_it->get<std::string>();
                } else {
                    message += "（服务端没有给原因）";
                }
                const auto code_it = values.find("error_code");
                if (code_it != values.end() && code_it->is_number()) {
                    message += "（error_code=" + std::to_string(code_it->get<int>()) + "）";
                }
                return fail(std::move(message));
            }

            const auto transform_it = values.find("transform");
            if (transform_it == values.end() || !transform_it->is_object()) {
                return fail("坐标变换回包里没有 transform 字段");
            }

            // 方向校验：header.frame_id 必须是 target，child_frame_id 必须是 source
            std::string header_frame;
            double stamp = 0.0;
            const auto header_it = transform_it->find("header");
            if (header_it != transform_it->end() && header_it->is_object()) {
                const auto frame_it = header_it->find("frame_id");
                if (frame_it != header_it->end() && frame_it->is_string()) {
                    header_frame = frame_it->get<std::string>();
                }
                stamp = stamp_seconds(*header_it);
            }
            std::string child_frame;
            const auto child_it = transform_it->find("child_frame_id");
            if (child_it != transform_it->end() && child_it->is_string()) {
                child_frame = child_it->get<std::string>();
            }
            if (header_frame != to_string(target) || child_frame != to_string(source)) {
                return fail(std::string("坐标变换方向不对：服务端返回 header.frame_id=\"") + header_frame +
                            "\"、child_frame_id=\"" + child_frame + "\"，期望 \"" + to_string(target) + "\" ← \"" +
                            to_string(source) + "\"");
            }

            const auto inner_it = transform_it->find("transform");
            if (inner_it == transform_it->end() || !inner_it->is_object()) {
                return fail("坐标变换回包里 transform.transform 不是对象");
            }
            const auto translation_it = inner_it->find("translation");
            const auto rotation_it = inner_it->find("rotation");
            if (translation_it == inner_it->end() || !translation_it->is_object()) {
                return fail("坐标变换回包里缺少 translation");
            }
            if (rotation_it == inner_it->end() || !rotation_it->is_object()) {
                return fail("坐标变换回包里缺少 rotation");
            }

            out.translation = vec3(*translation_it);
            out.rotation = quat(*rotation_it);
            out.stamp = stamp;
            return true;
        }

        bool parse_laser_scan(const nlohmann::json& msg, double received_at, LaserFrame& out) {
            if (!msg.is_object()) {
                return false;
            }
            const auto ranges_it = msg.find("ranges");
            if (ranges_it == msg.end() || !ranges_it->is_array()) {
                return false;
            }

            out.ranges.clear();
            out.ranges.reserve(ranges_it->size());
            for (const auto& value : *ranges_it) {
                out.ranges.push_back(elem(value));
            }

            out.angle_min = num(msg, "angle_min");
            out.angle_max = num(msg, "angle_max");
            out.angle_increment = num(msg, "angle_increment");
            out.range_min = num(msg, "range_min");
            out.range_max = num(msg, "range_max");
            out.scan_time = num(msg, "scan_time");
            out.time_increment = num(msg, "time_increment");

            const auto header_it = msg.find("header");
            out.stamp = (header_it != msg.end()) ? stamp_seconds(*header_it) : 0.0;
            out.received_at = received_at;
            return true;
        }

        bool parse_imu(const nlohmann::json& msg, double received_at, ImuFrame& out) {
            if (!msg.is_object()) {
                return false;
            }

            const auto orientation_it = msg.find("orientation");
            const auto angular_it = msg.find("angular_velocity");
            const auto linear_it = msg.find("linear_acceleration");
            if (angular_it == msg.end() || linear_it == msg.end()) {
                return false;
            }

            out.orientation = (orientation_it != msg.end() && orientation_it->is_object())
                                  ? quat(*orientation_it)
                                  : Quat{};
            out.angular_velocity = vec3(*angular_it);
            out.linear_acceleration = vec3(*linear_it);

            const auto header_it = msg.find("header");
            out.stamp = (header_it != msg.end()) ? stamp_seconds(*header_it) : 0.0;
            out.received_at = received_at;
            return true;
        }

        bool parse_odom(const nlohmann::json& msg, double received_at, OdomPose& out) {
            if (!msg.is_object()) {
                return false;
            }
            const auto pose_it = msg.find("pose");
            if (pose_it == msg.end() || !pose_it->is_object()) {
                return false;
            }
            const auto inner_it = pose_it->find("pose");
            if (inner_it == pose_it->end() || !inner_it->is_object()) {
                return false;
            }

            const auto position_it = inner_it->find("position");
            const auto orientation_it = inner_it->find("orientation");
            const Quat orientation =
                (orientation_it != inner_it->end() && orientation_it->is_object()) ? quat(*orientation_it) : Quat{};

            const auto twist_it = msg.find("twist");
            Vector3 linear{};
            Vector3 angular{};
            if (twist_it != msg.end() && twist_it->is_object()) {
                const auto twist_inner = twist_it->find("twist");
                if (twist_inner != twist_it->end() && twist_inner->is_object()) {
                    const auto linear_it = twist_inner->find("linear");
                    const auto angular_it = twist_inner->find("angular");
                    if (linear_it != twist_inner->end()) {
                        linear = vec3(*linear_it);
                    }
                    if (angular_it != twist_inner->end()) {
                        angular = vec3(*angular_it);
                    }
                }
            }

            const auto header_it = msg.find("header");

            out.position = (position_it != inner_it->end()) ? vec3(*position_it) : Vector3{};
            out.yaw_rad = orientation.yaw();
            out.linear_velocity = linear;
            out.angular_velocity = angular;
            out.stamp = (header_it != msg.end()) ? stamp_seconds(*header_it) : 0.0;
            out.received_at = received_at;
            return true;
        }

    } // namespace detail
} // namespace rosmaster
