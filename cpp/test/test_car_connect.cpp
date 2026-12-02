#include "check.h"

#include "rosmaster/car.h"

int main() {
    rosmaster::CarOptions options;
    options.connect_timeout = 2.0;
    options.settle = 0.0;
    rosmaster::Car car(options);

    // 一开始没连接
    CHECK(!car.is_connected());

    // 9 号是 discard 端口，本机没人监听 —— 连接必须失败
    CHECK(!car.try_connect("127.0.0.1", 9));
    CHECK(!car.is_connected());
    CHECK(!car.last_error().empty());
    std::cout << "  失败信息：" << car.last_error() << "\n";

    // 未连接时所有数据接口都给 LossConnection，而不是 Empty / 崩溃
    rosmaster::OdomPose pose;
    CHECK(car.get_odom_pose(pose) == rosmaster::ResponseCode::LossConnection);
    rosmaster::LaserFrame scan;
    CHECK(car.get_laser_frame(scan) == rosmaster::ResponseCode::LossConnection);
    CHECK(car.peek_laser_frame(scan) == rosmaster::ResponseCode::LossConnection);
    rosmaster::ImuFrame imu;
    CHECK(car.get_imu_frame(imu) == rosmaster::ResponseCode::LossConnection);
    CHECK(car.send_vel_cmd(0.1) == rosmaster::ResponseCode::LossConnection);

    rosmaster::Transform tf;
    CHECK(car.get_transform(rosmaster::FrameId::BaseLink, rosmaster::FrameId::LaserLink, tf) ==
          rosmaster::ResponseCode::LossConnection);

    // 从没连成功过，重连应直接失败
    CHECK(!car.try_reconnect());

    // terminate 幂等
    car.terminate();
    car.terminate();
    CHECK(!car.is_connected());

    return test::report("test_car_connect");
}
