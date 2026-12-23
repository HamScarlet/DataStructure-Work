#pragma once

#include <algorithm>
#include <array>
#include <cstddef>
#include <limits>
#include <string>
#include <utility>
#include <vector>

namespace algorithm_practice {

// 课程单项算法。动作历史采用两个定长顺序栈实现撤销与重做。
constexpr std::size_t kMaxStackSize = 100;

enum class RobotAction {
    Forward,
    Back,
    TurnLeft,
    TurnRight,
};

inline const char* action_name(RobotAction action) {
    switch (action) {
        case RobotAction::Forward: return "Forward";
        case RobotAction::Back: return "Back";
        case RobotAction::TurnLeft: return "Turn Left";
        case RobotAction::TurnRight: return "Turn Right";
    }
    return "Unknown";
}

struct ActionStack {
    std::array<RobotAction, kMaxStackSize> undo_stack{};
    std::array<RobotAction, kMaxStackSize> redo_stack{};
    // 栈顶为 -1 表示空栈，压栈和弹栈均只移动栈顶下标。
    int undo_top = -1;
    int redo_top = -1;
};

inline bool do_action(ActionStack& stack, RobotAction action) {
    if (stack.undo_top >= static_cast<int>(kMaxStackSize) - 1) {
        return false;
    }
    stack.undo_stack[++stack.undo_top] = action;
    stack.redo_top = -1;  // 执行新动作后丢弃旧的重做分支。
    return true;
}

// 撤销与重做都是一次出栈和一次入栈，耗时 O(1)。
inline bool undo_action(ActionStack& stack, RobotAction& action) {
    if (stack.undo_top < 0 || stack.redo_top >= static_cast<int>(kMaxStackSize) - 1) {
        return false;
    }
    action = stack.undo_stack[stack.undo_top--];
    stack.redo_stack[++stack.redo_top] = action;
    return true;
}

inline bool redo_action(ActionStack& stack, RobotAction& action) {
    if (stack.redo_top < 0 || stack.undo_top >= static_cast<int>(kMaxStackSize) - 1) {
        return false;
    }
    action = stack.redo_stack[stack.redo_top--];
    stack.undo_stack[++stack.undo_top] = action;
    return true;
}

// 串处理：逐字节更新字符串缓冲，遇 '#' 清空，遇 ';' 输出当前指令。
constexpr std::size_t kMaxSerialCommandLength = 255;

struct SerialParser {
    std::string buffer;
};

inline bool feed_byte(SerialParser& parser, char byte, std::string& command) {
    if (byte == '#') {
        parser.buffer.clear();
        return false;
    }
    if (byte == ';') {
        command = parser.buffer;
        parser.buffer.clear();
        return true;
    }
    if (parser.buffer.size() < kMaxSerialCommandLength) {
        parser.buffer.push_back(byte);
    }
    return false;
}

// 图建模：将 10×10 栅格隐式表示为四邻接图，可通行边的权重为 1。
constexpr int kMapWidth = 10;
constexpr int kMapHeight = 10;
constexpr int kInfinity = std::numeric_limits<int>::max();

using Grid = std::array<std::array<int, kMapWidth>, kMapHeight>;

struct Position {
    int x = 0;
    int y = 0;
};

// 两张按顶点编号索引的顺序表保存最短距离与前驱，供路径回溯。
struct DijkstraResult {
    std::array<int, kMapWidth * kMapHeight> distance{};
    std::array<int, kMapWidth * kMapHeight> previous{};
};

inline bool in_bounds(Position p) {
    return p.x >= 0 && p.x < kMapWidth && p.y >= 0 && p.y < kMapHeight;
}

// 用行主序把二维栅格坐标编码为一维顶点编号。
inline int position_id(Position p) {
    return p.y * kMapWidth + p.x;
}

inline Position id_position(int id) {
    return Position{id % kMapWidth, id / kMapWidth};
}

// Dijkstra：线性选取未确定的最短距离顶点，再松弛其邻边，耗时 O(V²)。
inline bool dijkstra(const Grid& grid, Position start, DijkstraResult& result) {
    if (!in_bounds(start) || grid[start.y][start.x] == 1) {
        return false;
    }

    result.distance.fill(kInfinity);
    result.previous.fill(-1);
    std::array<bool, kMapWidth * kMapHeight> visited{};
    result.distance[position_id(start)] = 0;

    constexpr Position directions[] = {{0, -1}, {0, 1}, {-1, 0}, {1, 0}};
    for (int count = 0; count < kMapWidth * kMapHeight; ++count) {
        int current_id = -1;
        int current_distance = kInfinity;
        for (int id = 0; id < kMapWidth * kMapHeight; ++id) {
            if (!visited[id] && result.distance[id] < current_distance) {
                current_id = id;
                current_distance = result.distance[id];
            }
        }
        if (current_id < 0) {
            break;
        }
        visited[current_id] = true;
        const Position current = id_position(current_id);

        for (const Position direction : directions) {
            const Position next{current.x + direction.x, current.y + direction.y};
            if (!in_bounds(next) || grid[next.y][next.x] == 1) {
                continue;
            }
            const int next_id = position_id(next);
            const int candidate_distance = current_distance + 1;
            if (candidate_distance < result.distance[next_id]) {
                result.distance[next_id] = candidate_distance;
                result.previous[next_id] = current_id;
            }
        }
    }
    return true;
}

inline bool find_path(const DijkstraResult& result, Position target,
                      std::vector<Position>& path) {
    path.clear();
    if (!in_bounds(target)) {
        return false;
    }

    int id = position_id(target);
    if (result.distance[id] == kInfinity) {
        return false;
    }
    // 沿前驱从终点回溯，再反转为起点到终点的路径。
    while (id >= 0) {
        path.push_back(id_position(id));
        id = result.previous[id];
    }
    std::reverse(path.begin(), path.end());
    return !path.empty();
}

// 点云预处理：对顺序容器中的点按距离原地快速排序。
struct LidarPoint {
    float angle = 0.0f;
    float distance = 0.0f;
};

inline void quick_sort_lidar(std::vector<LidarPoint>& points, int left, int right) {
    if (left >= right) {
        return;
    }
    int i = left;
    int j = right;
    // 以中间点距离为基准，左右指针相向划分后递归处理子区间。
    const float pivot = points[left + (right - left) / 2].distance;
    while (i <= j) {
        while (points[i].distance < pivot) ++i;
        while (points[j].distance > pivot) --j;
        if (i <= j) {
            std::swap(points[i], points[j]);
            ++i;
            --j;
        }
    }
    if (left < j) quick_sort_lidar(points, left, j);
    if (i < right) quick_sort_lidar(points, i, right);
}

inline void quick_sort_lidar(std::vector<LidarPoint>& points) {
    if (points.size() > 1) {
        quick_sort_lidar(points, 0, static_cast<int>(points.size()) - 1);
    }
}

}  // namespace algorithm_practice
