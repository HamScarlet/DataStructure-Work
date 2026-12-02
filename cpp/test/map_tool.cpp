/*
 * 跨语言往返用的命令行小工具：
 *   map_tool write <dir>   写一张已知图案的地图，并打印 VALUES=<...>
 *   map_tool read  <yaml>  读地图，打印 SIZE= / RES= / VALUES=<...>
 *
 * 由 test/cross_check.py 驱动，和 Python 的 rosmaster_gridmap 对拍。
 */

#include <cstdint>
#include <filesystem>
#include <iostream>
#include <string>
#include <vector>

#ifdef _WIN32
#include <windows.h>
#endif

#include "rosmaster/gridMap.h"

namespace {

    /*
     * Windows 上 argv 是本机 ANSI 编码（中文机器上是 GBK），而 std::filesystem
     * 在 MinGW 下按 UTF-8 解释窄字符串。直接拿 argv 构造 path，遇到中文目录会抛
     * "Illegal byte sequence"。先转成宽字符再构造。
     */
    std::filesystem::path path_from_argv(const char* text) {
#ifdef _WIN32
        const int length = ::MultiByteToWideChar(CP_ACP, 0, text, -1, nullptr, 0);
        if (length <= 1) {
            return std::filesystem::path(text);
        }
        std::wstring wide(static_cast<std::size_t>(length), L'\0');
        ::MultiByteToWideChar(CP_ACP, 0, text, -1, wide.data(), length);
        wide.resize(static_cast<std::size_t>(length - 1));
        return std::filesystem::path(wide);
#else
        return std::filesystem::path(text);
#endif
    }

    constexpr int kWidth = 8;
    constexpr int kHeight = 6;

    // 已知图案：含 0 / 100 / -1，外加一个中间值 37
    std::vector<int> pattern() {
        std::vector<int> values;
        values.reserve(static_cast<std::size_t>(kWidth * kHeight));
        for (int y = 0; y < kHeight; ++y) {
            for (int x = 0; x < kWidth; ++x) {
                switch ((x + y) % 3) {
                case 0:
                    values.push_back(0);
                    break;
                case 1:
                    values.push_back(100);
                    break;
                default:
                    values.push_back(-1);
                    break;
                }
            }
        }
        values[0] = 0;                                    // (0,0) 空闲
        values[5 * kWidth + 7] = 100;                     // (7,5) 占据
        values[2 * kWidth + 3] = 37;                      // (3,2) 中间值
        return values;
    }

    void print_values(const std::vector<int>& values) {
        std::cout << "VALUES=";
        for (std::size_t i = 0; i < values.size(); ++i) {
            if (i != 0) {
                std::cout << ',';
            }
            std::cout << values[i];
        }
        std::cout << "\n";
    }

} // namespace

int main(int argc, char** argv) {
    if (argc < 3) {
        std::cerr << "usage: map_tool write <dir> | map_tool read <yaml>\n";
        return 2;
    }
    const std::string command = argv[1];
    // 不要用 u8path：Windows 的 argv 是本机 ANSI 编码，不是 UTF-8
    const std::filesystem::path path = path_from_argv(argv[2]);

    if (command == "write") {
        std::filesystem::create_directories(path);
        rosmaster::GridMap map(kWidth, kHeight, 0.05);
        const std::vector<int> values = pattern();
        for (int y = 0; y < kHeight; ++y) {
            for (int x = 0; x < kWidth; ++x) {
                map.set(x, y, static_cast<std::int8_t>(values[static_cast<std::size_t>(y * kWidth + x)]));
            }
        }
        std::string error;
        const auto yaml = path / "cpp_map.yaml";
        if (!map.save(yaml, &error)) {
            std::cerr << "save failed: " << error << "\n";
            return 1;
        }
        print_values(values);
        std::cout << "PATH=" << yaml.u8string() << "\n";
        std::cout << "SIZE=" << map.width() << "x" << map.height() << "\n";
        return 0;
    }

    if (command == "stats") {
        rosmaster::GridMap map(1, 1, 1.0);
        std::string error;
        std::string warning;
        if (!rosmaster::GridMap::load(path, map, &error, &warning)) {
            std::cerr << "load failed: " << error << "\n";
            return 1;
        }
        std::cout << "SIZE=" << map.width() << "x" << map.height() << "\n";
        std::cout << "RES=" << map.resolution() << "\n";
        std::cout << "UNKNOWN=" << map.count(rosmaster::GridMap::UNKNOWN) << "\n";
        std::cout << "FREE=" << map.count(rosmaster::GridMap::FREE) << "\n";
        std::cout << "OCCUPIED=" << map.count(rosmaster::GridMap::OCCUPIED) << "\n";
        std::cout << "WARN=" << warning << "\n";
        return 0;
    }

    if (command == "dump") {
        rosmaster::GridMap map(1, 1, 1.0);
        std::string error;
        if (!rosmaster::GridMap::load(path, map, &error)) {
            std::cerr << "load failed: " << error << "\n";
            return 1;
        }
        std::cout << "SIZE=" << map.width() << "x" << map.height() << "\n";
        // 从图像顶部往下（y = height-1 -> 0），方便和 PNG 对照
        for (int y = map.height() - 1; y >= 0; --y) {
            std::string line;
            line.reserve(static_cast<std::size_t>(map.width()));
            for (int x = 0; x < map.width(); ++x) {
                const std::int8_t value = map.get(x, y);
                line.push_back(value == rosmaster::GridMap::UNKNOWN
                                   ? 'U'
                                   : (value == rosmaster::GridMap::OCCUPIED ? 'O' : 'F'));
            }
            std::cout << "ROW=" << y << ' ' << line << "\n";
        }
        return 0;
    }

    if (command == "read") {
        rosmaster::GridMap map(1, 1, 1.0);
        std::string error;
        if (!rosmaster::GridMap::load(path, map, &error)) {
            std::cerr << "load failed: " << error << "\n";
            return 1;
        }
        std::string values;
        for (int y = 0; y < map.height(); ++y) {
            for (int x = 0; x < map.width(); ++x) {
                values += (values.empty() ? "" : ",") + std::to_string(map.get(x, y));
            }
        }
        std::cout << "SIZE=" << map.width() << "x" << map.height() << "\n";
        std::cout << "RES=" << map.resolution() << "\n";
        std::cout << "VALUES=" << values << "\n";
        return 0;
    }

    std::cerr << "unknown command: " << command << "\n";
    return 2;
}
