#pragma once

/*
 * 二维栅格地图容器。
 *
 * 约定（与 rosmaster_gridmap 一致）：
 *   - (0,0) 在**左下角**，x 向右（列），y 向上（行）
 *   - data() 行主序：下标 = y * width + x
 *   - 内部值：-1 未知 / 0..100 占据程度
 *   - 建图时允许中间值；落盘（save）时才按 trinary 阈值压成三值
 *
 * 本类不管理世界坐标：YAML 里的 origin 只是格式占位符。
 */

#include <cstdint>
#include <filesystem>
#include <string>
#include <vector>

namespace rosmaster {

    class GridMap {
    public:
        static constexpr std::int8_t UNKNOWN = -1;
        static constexpr std::int8_t FREE = 0;
        static constexpr std::int8_t OCCUPIED = 100;

        // 尺寸/分辨率非法时：debug 下 assert，release 下夹到合法值
        GridMap(int width, int height, double resolution);

        int width() const { return width_; }
        int height() const { return height_; }
        double resolution() const { return resolution_; }

        bool contains(int x, int y) const {
            return x >= 0 && y >= 0 && x < width_ && y < height_;
        }

        // 越界：debug assert；release 返回 UNKNOWN
        std::int8_t get(int x, int y) const;

        // 越界：debug assert；release 忽略这次写入。值域夹到 [-1, 100]
        void set(int x, int y, std::int8_t value);

        std::vector<std::int8_t>& data() { return data_; }
        const std::vector<std::int8_t>& data() const { return data_; }

        int count(std::int8_t value) const;

        /*
         * 写 YAML（固定模板）+ 同名 .pgm。这是唯一会把中间值压成三值的出口。
         * 失败时把原因写进 *error。
         */
        bool save(const std::filesystem::path& yaml, std::string* error = nullptr) const;

        // 从 YAML 读；PGM 由 YAML 里的 image 字段指定（相对 yaml 所在目录）。
        // warning 非空表示"文件读出来了，但这份 YAML 会误导你"（对标 Python 版的 RuntimeWarning）。
        static bool load(const std::filesystem::path& yaml,
                         GridMap& out,
                         std::string* error = nullptr,
                         std::string* warning = nullptr);

    private:
        int width_ = 0;
        int height_ = 0;
        double resolution_ = 0.;
        std::vector<std::int8_t> data_{};
    };

} // namespace rosmaster
