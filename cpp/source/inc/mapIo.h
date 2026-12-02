#pragma once

/*
 * ROS 2 地图文件的读写（私有）：YAML 模板 + 自己实现的 P5 PGM。
 *
 * 三值编码（trinary）：
 *   内部 0   -> 254（白，空闲）
 *   内部 100 -> 0  （黑，占据）
 *   内部 -1  -> 205（灰，未知）
 *   中间值按阈值压：> 0.65 归占据，< 0.196 归空闲，其余归未知
 *
 * YAML 写死模板；读的时候只做逐行扫描，只认 7 个键，origin 跳过不解释。
 */

#include <cstdint>
#include <filesystem>
#include <string>
#include <vector>

namespace rosmaster {
    namespace detail {

        constexpr std::uint8_t kPixelOccupied = 0;
        constexpr std::uint8_t kPixelFree = 254;
        constexpr std::uint8_t kPixelUnknown = 205;

        constexpr double kOccupiedThresh = 0.65;
        constexpr double kFreeThresh = 0.196;

        // 写 PGM 前要用的 YAML 元信息
        struct MapMeta {
            std::string image{};  // YAML 里的 image 字段（文件名，不带目录）
            double resolution = 0.;
            bool negate = false;
            double occupied_thresh = kOccupiedThresh;
            double free_thresh = kFreeThresh;
        };

        std::uint8_t value_to_pixel(std::int8_t value);
        std::int8_t pixel_to_value(std::uint8_t pixel,
                                   bool negate,
                                   double occupied_thresh,
                                   double free_thresh);

        // 写 P5：P5\n<w> <h>\n255\n + 逐行像素；图像第一行对应地图 y = height-1
        bool write_pgm(const std::filesystem::path& path,
                       int width,
                       int height,
                       const std::vector<std::int8_t>& data,
                       std::string* error);

        // 读 P5：支持 # 注释、CRLF、maxval 1..65535；读出的值只有 -1 / 0 / 100
        // unknown_pixels（可选）回填灰度恰好是 205 的像素个数，用于 free_thresh 过高时的告警
        bool read_pgm(const std::filesystem::path& path,
                      int& width,
                      int& height,
                      std::vector<std::int8_t>& data,
                      const MapMeta& meta,
                      int* unknown_pixels,
                      std::string* error);

        bool write_yaml(const std::filesystem::path& path, const MapMeta& meta, std::string* error);

        bool read_yaml(const std::filesystem::path& path, MapMeta& meta, std::string* error);

    } // namespace detail
} // namespace rosmaster
