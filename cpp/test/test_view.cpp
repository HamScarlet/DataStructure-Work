/*
 * 显示窗口的自动冒烟测试。
 *
 * 覆盖：create() 同步返回、窗口存活、update() 不阻塞、主线程卡 3 秒窗口还在、
 *      大图不崩、close() 幂等、关闭后 update 不崩。
 *
 * 「拖动/缩放是否流畅」只能人眼看——这个程序跑起来时你可以顺手拖一下。
 * 不注册进 ctest（需要有显示环境）。
 */

#include <chrono>
#include <cstdint>
#include <iostream>
#include <string>
#include <thread>

#include "check.h"
#include "rosmaster/mapView.h"

int main() {
    std::string error;
    auto view = rosmaster::MapView::create("test_view · 可以试试拖动和缩放", &error);
    if (!view) {
        std::cerr << "创建窗口失败：" << error << "\n";
        return 1;
    }
    CHECK(view->is_open());

    rosmaster::GridMap grid(122, 123, 0.05);
    for (int y = 0; y < grid.height(); ++y) {
        for (int x = 0; x < grid.width(); ++x) {
            const std::int8_t value = ((x / 10 + y / 10) % 2 == 0) ? rosmaster::GridMap::FREE
                                                                  : rosmaster::GridMap::OCCUPIED;
            grid.set(x, y, value);
        }
    }
    grid.set(0, 0, rosmaster::GridMap::UNKNOWN);
    view->update(grid);
    std::this_thread::sleep_for(std::chrono::milliseconds(300));
    CHECK(view->is_open());

    // 主线程卡 3 秒：窗口应该仍然活着、还能拖
    std::this_thread::sleep_for(std::chrono::seconds(3));
    CHECK(view->is_open());

    // 大图（1000x1000）也不该崩
    rosmaster::GridMap big(1000, 1000, 0.01);
    view->update(big);
    std::this_thread::sleep_for(std::chrono::milliseconds(300));
    CHECK(view->is_open());

    // 关闭幂等 + 关闭后 update 不崩
    view->close();
    CHECK(!view->is_open());
    view->close();
    CHECK(!view->is_open());
    view->update(grid);
    CHECK(!view->is_open());

    std::cout << "（窗口已关闭）\n";
    return test::report("test_view");
}
