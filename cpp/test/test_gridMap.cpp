#include "check.h"

#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <string>
#include <vector>

#ifdef _WIN32
#include <windows.h>
#endif

#include "rosmaster/gridMap.h"

namespace {

    // 按可执行文件位置找 testdata，这样用 ctest 跑和直接双击/命令行跑都一样
    std::filesystem::path executable_dir() {
#ifdef _WIN32
        wchar_t buffer[32768];
        const DWORD length = ::GetModuleFileNameW(nullptr, buffer, 32768);
        return std::filesystem::path(std::wstring(buffer, buffer + length)).parent_path();
#else
        return std::filesystem::current_path();
#endif
    }

    // 由 CMake 注入：testdata 相对 build 根（test 二进制在 build/test/）
    const std::filesystem::path kBuildDir = executable_dir().parent_path();
    const std::filesystem::path kDataDir = kBuildDir / TEST_DATA_DIR;
    const std::filesystem::path kOutDir = kBuildDir / TEST_OUT_DIR;

    std::string read_all(const std::filesystem::path& path) {
        std::ifstream in(path, std::ios::binary);
        return std::string(std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>());
    }

    std::vector<std::int8_t> row(const rosmaster::GridMap& map, int y) {
        std::vector<std::int8_t> out;
        for (int x = 0; x < map.width(); ++x) {
            out.push_back(map.get(x, y));
        }
        return out;
    }

} // namespace

int main() {
    std::filesystem::create_directories(kOutDir);

    // ------------------------------------------------------------ 基本容器
    {
        rosmaster::GridMap map(4, 3, 0.05);
        CHECK(map.width() == 4);
        CHECK(map.height() == 3);
        CHECK(map.count(rosmaster::GridMap::UNKNOWN) == 12);

        map.set(0, 0, rosmaster::GridMap::FREE);
        map.set(3, 2, rosmaster::GridMap::OCCUPIED);
        map.set(1, 1, 37); // 中间值

        CHECK(map.get(0, 0) == 0);
        CHECK(map.get(3, 2) == 100);
        CHECK(map.get(1, 1) == 37);
        CHECK(!map.contains(4, 0));
        CHECK(!map.contains(-1, 0));

        // 越界读写：debug 下是 assert（所以这里不触发），release 下不崩
#ifdef NDEBUG
        CHECK(map.get(99, 99) == rosmaster::GridMap::UNKNOWN);
        map.set(-1, -1, 50);
        CHECK(map.count(50) == 0);
#endif

        // 值域外的写入被夹住
        map.set(2, 2, 127);
        CHECK(map.get(2, 2) == 100);
    }

    // ------------------------------------------------------ 落盘格式（YAML）
    {
        rosmaster::GridMap map(3, 2, 0.05);
        map.set(0, 0, rosmaster::GridMap::FREE);
        map.set(1, 1, rosmaster::GridMap::OCCUPIED);

        const auto yaml = kOutDir / "format.yaml";
        std::string error;
        CHECK(map.save(yaml, &error));

        const std::string text = read_all(yaml);
        const std::string expected =
            "image: format.pgm\n"
            "resolution: 0.05\n"
            "origin:\n"
            "- 0.0\n"
            "- 0.0\n"
            "- 0.0\n"
            "negate: 0\n"
            "occupied_thresh: 0.65\n"
            "free_thresh: 0.196\n"
            "mode: trinary\n";
        CHECK(text == expected);
        if (text != expected) {
            std::cout << "  实际 YAML:\n" << text;
        }

        // PGM：P5 头 + 3*2 字节，行序翻转（地图 y=1 是图像第一行）
        const std::string pgm = read_all(kOutDir / "format.pgm");
        CHECK(pgm.rfind("P5\n3 2\n255\n", 0) == 0);
        CHECK(pgm.size() == 11 + 6);
        // 地图 (0,0)=FREE -> 图像最后一行第一格 = 254
        CHECK(static_cast<std::uint8_t>(pgm[11 + 3]) == 254);
        // 地图 (1,1)=OCCUPIED -> 图像第一行第二格 = 0
        CHECK(static_cast<std::uint8_t>(pgm[11 + 1]) == 0);
        // 其余是未知 = 205
        CHECK(static_cast<std::uint8_t>(pgm[11 + 0]) == 205);
    }

    // -------------------------------------------------- 中间值落盘后被压平
    {
        rosmaster::GridMap map(5, 1, 0.1);
        const std::int8_t values[] = {0, 19, 37, 66, 100};
        for (int i = 0; i < 5; ++i) {
            map.set(i, 0, values[i]);
        }
        const auto yaml = kOutDir / "trinary.yaml";
        std::string error;
        CHECK(map.save(yaml, &error));

        rosmaster::GridMap reloaded(1, 1, 1.0);
        CHECK(rosmaster::GridMap::load(yaml, reloaded, &error));
        CHECK(reloaded.width() == 5);
        // 0 -> 0，19 -> 0，37 -> -1，66 -> 100，100 -> 100
        CHECK(reloaded.get(0, 0) == 0);
        CHECK(reloaded.get(1, 0) == 0);
        CHECK(reloaded.get(2, 0) == -1);
        CHECK(reloaded.get(3, 0) == 100);
        CHECK(reloaded.get(4, 0) == 100);
    }

    // ------------------------------------------------ 读写往返（上下不颠倒）
    {
        rosmaster::GridMap map(6, 4, 0.05);
        for (int y = 0; y < map.height(); ++y) {
            for (int x = 0; x < map.width(); ++x) {
                map.set(x, y, static_cast<std::int8_t>((x == y) ? 100 : -1));
            }
        }
        const auto yaml = kOutDir / "roundtrip.yaml";
        std::string error;
        CHECK(map.save(yaml, &error));

        rosmaster::GridMap reloaded(1, 1, 1.0);
        CHECK(rosmaster::GridMap::load(yaml, reloaded, &error));
        CHECK(reloaded.width() == 6);
        CHECK(reloaded.height() == 4);
        CHECK(test::close(reloaded.resolution(), 0.05));
        for (int y = 0; y < 4; ++y) {
            CHECK(row(reloaded, y) == row(map, y));
        }
    }

    // ------------------------------------------------ 读真实产物（Python 写的）
    {
        rosmaster::GridMap map(1, 1, 1.0);
        std::string error;
        const auto yaml = kDataDir / "matched_map.yaml";
        CHECK(rosmaster::GridMap::load(yaml, map, &error));
        if (!error.empty()) {
            std::cout << "  错误：" << error << "\n";
        }
        CHECK(map.width() == 122);
        CHECK(map.height() == 123);
        CHECK(test::close(map.resolution(), 0.05));
        // 三值：只能出现 -1 / 0 / 100
        for (std::int8_t value : map.data()) {
            CHECK(value == -1 || value == 0 || value == 100);
        }
        CHECK(map.count(100) > 0);
    }
    {
        rosmaster::GridMap map(1, 1, 1.0);
        std::string error;
        CHECK(rosmaster::GridMap::load(kDataDir / "maze_3_6x6.yaml", map, &error));
        CHECK(map.width() == 122);
        CHECK(map.height() == 123);
    }

    // ---------------------------------------------------------- 错误路径
    {
        rosmaster::GridMap map(1, 1, 1.0);
        std::string error;
        CHECK(!rosmaster::GridMap::load(kOutDir / "not_there.yaml", map, &error));
        CHECK(!error.empty());

        // mode 不是 trinary
        const auto bad_mode = kOutDir / "bad_mode.yaml";
        {
            std::ofstream out(bad_mode);
            out << "image: format.pgm\nresolution: 0.05\nmode: scale\n";
        }
        error.clear();
        CHECK(!rosmaster::GridMap::load(bad_mode, map, &error));
        CHECK(error.find("trinary") != std::string::npos);

        // 没有 image 字段
        const auto no_image = kOutDir / "no_image.yaml";
        {
            std::ofstream out(no_image);
            out << "resolution: 0.05\n";
        }
        error.clear();
        CHECK(!rosmaster::GridMap::load(no_image, map, &error));

        // image 指向不存在的文件
        const auto no_pgm = kOutDir / "no_pgm.yaml";
        {
            std::ofstream out(no_pgm);
            out << "image: nope.pgm\nresolution: 0.05\n";
        }
        error.clear();
        CHECK(!rosmaster::GridMap::load(no_pgm, map, &error));
    }

    // ------------------------------------------- PGM 头部：注释 + CRLF + maxval
    {
        // 手写一个带注释、CRLF 头、maxval=65535 的 2x1 PGM：
        // 图像第一行是全黑(0)，第二行是全白(65535)
        const auto pgm = kOutDir / "tricky.pgm";
        {
            std::ofstream out(pgm, std::ios::binary);
            out << "P5\r\n# comment line\r\n2 1\r\n65535\r\n";
            const unsigned char pixels[] = {0x00, 0x00, 0xFF, 0xFF}; // 2 个 16 位像素
            out.write(reinterpret_cast<const char*>(pixels), sizeof pixels);
        }
        const auto yaml = kOutDir / "tricky.yaml";
        {
            std::ofstream out(yaml);
            out << "image: tricky.pgm\nresolution: 0.05\nmode: trinary\n";
        }
        rosmaster::GridMap map(1, 1, 1.0);
        std::string error;
        CHECK(rosmaster::GridMap::load(yaml, map, &error));
        if (!error.empty()) {
            std::cout << "  错误：" << error << "\n";
        }
        CHECK(map.width() == 2);
        CHECK(map.height() == 1);
        CHECK(map.get(0, 0) == 100); // 黑
        CHECK(map.get(1, 0) == 0);   // 白
    }

    // ------------------------------------------- 真实案例（test/map 里的那份）
    {
        rosmaster::GridMap map(1, 1, 1.0);
        std::string error;
        std::string warning;
        CHECK(rosmaster::GridMap::load(kDataDir / "maze" / "maze_3_6x6.yaml", map, &error, &warning));
        if (!error.empty()) {
            std::cout << "  错误：" << error << "\n";
        }
        CHECK(map.width() == 122);
        CHECK(map.height() == 123);
        CHECK(test::close(map.resolution(), 0.05));

        // 这份 YAML 的 free_thresh=0.25：345 个灰格（未知）会被判定成空闲
        CHECK(map.count(rosmaster::GridMap::OCCUPIED) == 1542);
        CHECK(map.count(rosmaster::GridMap::FREE) == 13464);
        CHECK(map.count(rosmaster::GridMap::UNKNOWN) == 0);

        // 必须给出与 Python 版同义的告警
        CHECK(!warning.empty());
        CHECK(warning.find("free_thresh") != std::string::npos);
        if (!warning.empty()) {
            std::cout << "  警告：" << warning << "\n";
        }
    }

    // ------------------------------------------------------- 跨语言输入输出
    {
        // map_tool 会写这里；cross_check.py 读它
        rosmaster::GridMap map(8, 6, 0.05);
        for (int y = 0; y < map.height(); ++y) {
            for (int x = 0; x < map.width(); ++x) {
                map.set(x, y, static_cast<std::int8_t>((x * 13 + y * 7) % 101));
            }
        }
        std::string error;
        CHECK(map.save(kOutDir / "cpp_pattern.yaml", &error));
    }

    return test::report("test_gridMap");
}
