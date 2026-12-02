#pragma once

/*
 * 基础类型：向量、四元数、变换、坐标系枚举、返回码。
 * 这里全部是"纯数学 / 纯枚举"，不碰网络、不碰线程。
 */

#include <iosfwd>

namespace rosmaster {
    struct Vector3 {
        double x = 0.;
        double y = 0.;
        double z = 0.;

        Vector3 operator+(const Vector3& b) const noexcept;
        Vector3 operator-(const Vector3& b) const noexcept;

        friend Vector3 operator*(const Vector3& vec, double s) noexcept;
        friend Vector3 operator*(double s, const Vector3& vec) noexcept;

        double norm() const noexcept;
        double distance_to(const Vector3& target) const noexcept;

        Vector3() = default;
        Vector3(double x, double y, double z) : x(x), y(y), z(z) {}

        // TODO: 低优先级，有必要的话可以考虑提供一些其他方法
        friend std::ostream& operator<<(std::ostream&, const Vector3&);
    };

    /*
     * 单位四元数 (x, y, z, w)。
     * 乘法是四元数复合（先 b 后 a 记为 a * b）；rotate() 把向量从"源坐标系"转到
     * "目标坐标系"，前提是 this 是单位四元数。
     */
    struct Quat {
        double x = 0.;
        double y = 0.;
        double z = 0.;
        double w = 1.;

        Quat() = default;
        Quat(double x, double y, double z, double w) : x(x), y(y), z(z), w(w) {}

        Quat operator*(const Quat& b) const noexcept;
        Quat conjugate() const noexcept;
        double norm() const noexcept;
        Quat normalized() const noexcept;

        // v' = q * v * q⁻¹
        Vector3 rotate(const Vector3& v) const noexcept;

        // 绕 Z 轴的偏航角（弧度），0 表示朝向 +X
        double yaw() const noexcept;

        friend std::ostream& operator<<(std::ostream&, const Quat&);
    };

    /*
     * 一条坐标变换：p_target = rotation * p_source + translation。
     * 语义与远端 /lookup_transform 一致：header.frame_id = target，
     * child_frame_id = source。
     */
    struct Transform {
        Vector3 translation{};
        Quat rotation{};
        double stamp = 0.;  // 消息头时间（秒）；纯静态段为 0，含动态段时为仿真时间

        Transform() = default;
        Transform(const Vector3& translation, const Quat& rotation, double stamp = 0.)
            : translation(translation), rotation(rotation), stamp(stamp) {}

        Vector3 apply(const Vector3& p) const noexcept;
        Transform inverse() const noexcept;
    };

    // 坐标系 ID。线上字符串只在 tf 请求里出现，不暴露给使用者。
    enum class FrameId {
        Odom,              // 里程计推算出的、小车相对起点的坐标；与真实位置有误差
        BaseFootprint,     // 以车体在地面上的投影中心为原点的坐标系，意义不大
        BaseLink,          // 以车身几何中心为原点的坐标系，意义不大
        LaserLink,         // 以激光雷达物理所处位置为原点的坐标系，scan 数据的坐标就是基于它
        ImuLink            // 以 IMU 物理所处位置为原点的坐标系，无特殊意义
    };

    /*
     * 三个值的含义收得很窄：
     *   Success        —— 拿到了
     *   LossConnection —— 连接不可用，或服务调用失败
     *   Empty          —— 队列里没有新东西（只被 get_* / peek_* 使用）
     * get_transform 永远不返回 Empty。
     */
    enum class ResponseCode {
        Success,
        LossConnection,
        Empty
    };

    // FrameId -> 可读名字（诊断、日志用）
    const char* to_string(FrameId frame);
} // namespace rosmaster
