/*
 * 显示窗口的演示：
 *   1. 建窗（同步返回时窗口已经在桌面上）
 *   2. 每 100 ms 更新一次地图，画一个转动的"扫描"图案
 *   3. 中途让主线程睡 3 秒，验证窗口仍然能拖动 / 缩放（不出现「未响应」）
 *   4. 点窗口的 × 结束
 */

#include <chrono>
#include <cmath>
#include <iostream>
#include <thread>

#include <rosmaster/mapView.h>

int main() {
    std::string error;
    auto view = rosmaster::MapView::create("rosmaster 建图预览", &error);
    if (!view) {
        std::cerr << "创建窗口失败：" << error << "\n";
        return 1;
    }
    std::cout << "窗口已出现。点窗口的 × 结束。\n";

    rosmaster::GridMap grid(122, 123, 0.05);
    const int center_x = grid.width() / 2;
    const int center_y = grid.height() / 2;

    for (int frame = 0; frame < 600 && view->is_open(); ++frame) {
        const double angle = static_cast<double>(frame) * 0.08;
        const int radius = 40 + static_cast<int>(10.0 * std::sin(static_cast<double>(frame) * 0.05));

        for (int y = 0; y < grid.height(); ++y) {
            for (int x = 0; x < grid.width(); ++x) {
                const double dx = static_cast<double>(x - center_x);
                const double dy = static_cast<double>(y - center_y);
                const double distance = std::sqrt(dx * dx + dy * dy);
                const double direction = std::atan2(dy, dx);
                std::int8_t value = rosmaster::GridMap::UNKNOWN;
                if (distance < static_cast<double>(radius)) {
                    value = rosmaster::GridMap::FREE;
                }
                // 一条转动的"墙"
                if (std::fabs(distance - static_cast<double>(radius)) < 1.5 &&
                    std::fabs(std::remainder(direction - angle, 2.0 * 3.14159265358979)) < 0.5) {
                    value = rosmaster::GridMap::OCCUPIED;
                }
                grid.set(x, y, value);
            }
        }

        rosmaster::MapMarker marker;
        marker.x = static_cast<double>(center_x);
        marker.y = static_cast<double>(center_y);
        view->update(grid, marker);

        if (frame == 40) {
            std::cout << "主线程睡 3 秒 —— 窗口这时应该还能拖动/缩放\n";
            std::this_thread::sleep_for(std::chrono::seconds(3));
        } else {
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }
    }

    std::cout << "关闭窗口\n";
    view->close();
    return 0;
}
