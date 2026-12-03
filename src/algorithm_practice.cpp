#include "algorithm_practice.h"

/*
// Test/demo entry point, intentionally disabled. The reusable implementations
// are in Include/algorithm_practice.h; this file can be turned into a test
// driver when sample input files or a test framework are added.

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
