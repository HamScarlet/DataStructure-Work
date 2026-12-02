//
// Created by qwjioks on 2026/11/28.
//

#include "rosmaster/basicType.h"

#include <cmath>
#include <ostream>

namespace rosmaster {
    // ------------------------------------------------------------------ Vector3

    Vector3 Vector3::operator+(const Vector3& b) const noexcept {
        return {x + b.x, y + b.y, z + b.z};
    }

    Vector3 Vector3::operator-(const Vector3& b) const noexcept {
        return {x - b.x, y - b.y, z - b.z};
    }

    Vector3 operator*(const Vector3& vec, double s) noexcept {
        return {s * vec.x, s * vec.y, s * vec.z};
    }

    Vector3 operator*(double s, const Vector3& vec) noexcept {
        return vec * s;
    }

    double Vector3::norm() const noexcept {
        return std::sqrt(x * x + y * y + z * z);
    }

    double Vector3::distance_to(const Vector3& target) const noexcept {
        return (*this - target).norm();
    }

    std::ostream& operator<<(std::ostream& os, const Vector3& vec) {
        os << '(' << vec.x << ", " << vec.y << ", " << vec.z << ')';
        return os;
    }

    // --------------------------------------------------------------------- Quat

    Quat Quat::operator*(const Quat& b) const noexcept {
        return Quat(w * b.x + x * b.w + y * b.z - z * b.y,
                    w * b.y - x * b.z + y * b.w + z * b.x,
                    w * b.z + x * b.y - y * b.x + z * b.w,
                    w * b.w - x * b.x - y * b.y - z * b.z);
    }

    Quat Quat::conjugate() const noexcept {
        return Quat(-x, -y, -z, w);
    }

    double Quat::norm() const noexcept {
        return std::sqrt(x * x + y * y + z * z + w * w);
    }

    Quat Quat::normalized() const noexcept {
        const double length = norm();
        if (!(length > 0.)) {
            return Quat{};
        }
        return Quat(x / length, y / length, z / length, w / length);
    }

    Vector3 Quat::rotate(const Vector3& v) const noexcept {
        const Vector3 axis{x, y, z};
        // t = u × v
        const Vector3 cross{
            axis.y * v.z - axis.z * v.y,
            axis.z * v.x - axis.x * v.z,
            axis.x * v.y - axis.y * v.x};
        // t2 = u × t + w·t
        const Vector3 cross2{
            axis.y * cross.z - axis.z * cross.y + w * cross.x,
            axis.z * cross.x - axis.x * cross.z + w * cross.y,
            axis.x * cross.y - axis.y * cross.x + w * cross.z};
        return Vector3{v.x + 2. * cross2.x, v.y + 2. * cross2.y, v.z + 2. * cross2.z};
    }

    double Quat::yaw() const noexcept {
        return std::atan2(2. * (w * z + x * y), 1. - 2. * (y * y + z * z));
    }

    std::ostream& operator<<(std::ostream& os, const Quat& quat) {
        os << '(' << quat.x << ", " << quat.y << ", " << quat.z << ", " << quat.w << ')';
        return os;
    }

    // ---------------------------------------------------------------- Transform

    Vector3 Transform::apply(const Vector3& p) const noexcept {
        return rotation.rotate(p) + translation;
    }

    Transform Transform::inverse() const noexcept {
        const Quat inverse_rotation = rotation.conjugate();
        const Vector3 inverse_translation = inverse_rotation.rotate(translation);
        return Transform(Vector3{-inverse_translation.x, -inverse_translation.y, -inverse_translation.z},
                         inverse_rotation,
                         stamp);
    }

    // ------------------------------------------------------------------ FrameId

    const char* to_string(FrameId frame) {
        switch (frame) {
        case FrameId::Odom:
            return "odom";
        case FrameId::BaseFootprint:
            return "base_footprint";
        case FrameId::BaseLink:
            return "base_link";
        case FrameId::LaserLink:
            return "laser_link";
        case FrameId::ImuLink:
            return "imu_link";
        }
        return "?";
    }
} // namespace rosmaster
