#include "algorithm_practice.h"

/*
// 本地演示入口当前禁用。示例依次调用双栈、串解析、最短路径和点云排序。

#include <iostream>

int main() {
    using namespace algorithm_practice;

    ActionStack actions;
    do_action(actions, RobotAction::Forward);
    RobotAction action{};
    undo_action(actions, action);
    redo_action(actions, action);

    SerialParser parser;
    std::string command;
    for (char byte : std::string("#move;")) {
        if (feed_byte(parser, byte, command)) {
            std::cout << "Parsed command: " << command << '\n';
        }
    }

    Grid grid{};
    DijkstraResult result;
    std::vector<Position> path;
    if (dijkstra(grid, Position{0, 0}, result) &&
        find_path(result, Position{9, 9}, path)) {
        std::cout << "Path length: " << path.size() << '\n';
    }

    std::vector<LidarPoint> points{{90.0f, 2.0f}, {0.0f, 1.0f}};
    quick_sort_lidar(points);
}
*/
