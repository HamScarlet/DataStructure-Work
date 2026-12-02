#include "check.h"

#include <cmath>

#include "rosmaster/basicType.h"

using namespace rosmaster;

// 严格 C++17 下 M_PI 不保证存在
constexpr double kPi = 3.14159265358979323846;

int main() {
    // ---------------------------------------------------------------- Vector3
    const Vector3 a{1., 2., 3.};
    const Vector3 b{4., 5., 6.};

    CHECK(test::close((a + b).x, 5.));
    CHECK(test::close((a - b).z, -3.));
    CHECK(test::close((a * 2.).y, 4.));
    CHECK(test::close((2. * a).y, 4.));
    CHECK(test::close(a.norm(), std::sqrt(14.), 1e-12));
    CHECK(test::close(a.distance_to(b), std::sqrt(27.), 1e-12));

    // ------------------------------------------------------------------- Quat
    const Quat identity{};
    CHECK(test::close(identity.yaw(), 0., 1e-15));
    CHECK(test::close(identity.norm(), 1., 1e-15));

    // 绕 Z 转 180°
    const Quat half_turn{0., 0., 1., 0.};
    CHECK(test::close(half_turn.yaw(), kPi, 1e-12));

    const Vector3 flipped = half_turn.rotate(Vector3{1., 0., 0.});
    CHECK(test::close(flipped.x, -1.));
    CHECK(test::close(flipped.y, 0., 1e-12));

    // 绕 Z 转 90°：(1,0,0) -> (0,1,0)
    const double s = std::sqrt(0.5);
    const Quat quarter{s * 0., s * 0., s, s};
    const Vector3 quarter_turned = quarter.rotate(Vector3{1., 0., 0.});
    CHECK(test::close(quarter_turned.x, 0., 1e-12));
    CHECK(test::close(quarter_turned.y, 1., 1e-12));
    CHECK(test::close(quarter.yaw(), kPi / 2., 1e-12));

    // 复合：q * q⁻¹ = 单位
    const Quat composed = quarter * quarter.conjugate();
    CHECK(test::close(composed.x, 0., 1e-12));
    CHECK(test::close(composed.y, 0., 1e-12));
    CHECK(test::close(composed.z, 0., 1e-12));
    CHECK(test::close(composed.w, 1., 1e-12));

    // -------------------------------------------------------------- Transform
    // base_link <- laser_link：平移 (0.043, 0, 0.11)，绕 Z 转 180°
    const Transform laser_to_base{Vector3{0.043, 0., 0.11}, Quat{0., 0., 1., 6.123233995736766e-17}};
    const Vector3 origin_in_base = laser_to_base.apply(Vector3{0., 0., 0.});
    CHECK(test::close(origin_in_base.x, 0.043));
    CHECK(test::close(origin_in_base.z, 0.11));

    // 逆变换把点送回去
    const Transform base_to_laser = laser_to_base.inverse();
    const Vector3 point{0.5, -0.25, 0.75};
    const Vector3 round_trip = base_to_laser.apply(laser_to_base.apply(point));
    CHECK(test::close(round_trip.x, point.x, 1e-12));
    CHECK(test::close(round_trip.y, point.y, 1e-12));
    CHECK(test::close(round_trip.z, point.z, 1e-12));

    // ------------------------------------------------------------------ 命名
    CHECK(std::string(to_string(FrameId::LaserLink)) == "laser_link");
    CHECK(std::string(to_string(FrameId::BaseFootprint)) == "base_footprint");

    return test::report("test_basicType");
}
