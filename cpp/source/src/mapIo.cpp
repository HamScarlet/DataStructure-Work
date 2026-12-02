#include "mapIo.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cctype>
#include <cstdlib>
#include <fstream>
#include <sstream>
#include <utility>

namespace rosmaster {
    namespace detail {

        namespace {
            constexpr double kEpsilon = 1e-9;

            void set_error(std::string* error, std::string text) {
                if (error != nullptr) {
                    *error = std::move(text);
                }
            }

            std::string trim(std::string text) {
                const auto not_space = [](unsigned char c) { return std::isspace(c) == 0; };
                text.erase(text.begin(), std::find_if(text.begin(), text.end(), not_space));
                text.erase(std::find_if(text.rbegin(), text.rend(), not_space).base(), text.end());
                return text;
            }

            std::string format_number(double value) {
                char buffer[32];
                std::snprintf(buffer, sizeof buffer, "%.6g", value);
                return std::string(buffer);
            }

            std::string unquote(const std::string& text) {
                if (text.size() >= 2 && ((text.front() == '"' && text.back() == '"') ||
                                         (text.front() == '\'' && text.back() == '\''))) {
                    return text.substr(1, text.size() - 2);
                }
                return text;
            }

            // 跳过空白与 # 注释
            bool skip_filler(std::istream& in) {
                for (;;) {
                    const int c = in.peek();
                    if (c == std::char_traits<char>::eof()) {
                        return false;
                    }
                    if (c == '#') {
                        std::string ignored;
                        std::getline(in, ignored);
                        continue;
                    }
                    if (std::isspace(static_cast<unsigned char>(c)) != 0) {
                        in.get();
                        continue;
                    }
                    return true;
                }
            }

            bool read_header_token(std::istream& in, std::string& token) {
                if (!skip_filler(in)) {
                    return false;
                }
                token.clear();
                for (;;) {
                    const int c = in.peek();
                    if (c == std::char_traits<char>::eof()) {
                        break;
                    }
                    if (std::isspace(static_cast<unsigned char>(c)) != 0 || c == '#') {
                        break;
                    }
                    token.push_back(static_cast<char>(in.get()));
                }
                return !token.empty();
            }
        } // namespace

        std::uint8_t value_to_pixel(std::int8_t value) {
            if (value < 0) {
                return kPixelUnknown;
            }
            if (value >= 100) {
                return kPixelOccupied;
            }
            if (value == 0) {
                return kPixelFree;
            }
            // 中间值：按阈值压成三值
            const double occupancy = static_cast<double>(value) / 100.0;
            if (occupancy > kOccupiedThresh) {
                return kPixelOccupied;
            }
            if (occupancy < kFreeThresh) {
                return kPixelFree;
            }
            return kPixelUnknown;
        }

        std::int8_t pixel_to_value(std::uint8_t pixel, bool negate, double occupied_thresh, double free_thresh) {
            const double occupancy = negate ? (static_cast<double>(pixel) / 255.0)
                                            : ((255.0 - static_cast<double>(pixel)) / 255.0);
            if (occupancy > occupied_thresh + kEpsilon) {
                return 100;
            }
            if (occupancy < free_thresh - kEpsilon) {
                return 0;
            }
            return -1;
        }

        bool write_pgm(const std::filesystem::path& path,
                       int width,
                       int height,
                       const std::vector<std::int8_t>& data,
                       std::string* error) {
            if (width <= 0 || height <= 0) {
                set_error(error, "PGM 尺寸非法：" + std::to_string(width) + "x" + std::to_string(height));
                return false;
            }
            if (data.size() != static_cast<std::size_t>(width) * static_cast<std::size_t>(height)) {
                set_error(error, "栅格数量与尺寸对不上");
                return false;
            }

            std::ofstream out(path, std::ios::binary | std::ios::trunc);
            if (!out) {
                set_error(error, "打不开 PGM 文件（写入）：" + path.string());
                return false;
            }
            out << "P5\n" << width << " " << height << "\n255\n";

            std::vector<char> row(static_cast<std::size_t>(width));
            for (int y = height - 1; y >= 0; --y) {
                const std::size_t offset = static_cast<std::size_t>(y) * static_cast<std::size_t>(width);
                for (int x = 0; x < width; ++x) {
                    row[static_cast<std::size_t>(x)] =
                        static_cast<char>(value_to_pixel(data[offset + static_cast<std::size_t>(x)]));
                }
                out.write(row.data(), static_cast<std::streamsize>(row.size()));
            }
            out.flush();
            if (!out) {
                set_error(error, "写 PGM 时出错：" + path.string());
                return false;
            }
            return true;
        }

        bool read_pgm(const std::filesystem::path& path,
                      int& width,
                      int& height,
                      std::vector<std::int8_t>& data,
                      const MapMeta& meta,
                      int* unknown_pixels,
                      std::string* error) {
            std::ifstream in(path, std::ios::binary);
            if (!in) {
                set_error(error, "打不开 PGM 文件（读取）：" + path.string());
                return false;
            }

            std::string magic;
            std::string token;
            if (!read_header_token(in, magic) || magic != "P5") {
                set_error(error, "只支持 P5（二进制灰度）PGM，文件头是 \"" + magic + "\"：" + path.string());
                return false;
            }
            if (!read_header_token(in, token)) {
                set_error(error, "PGM 头部不完整（缺宽度）：" + path.string());
                return false;
            }
            const int parsed_width = std::atoi(token.c_str());
            if (!read_header_token(in, token)) {
                set_error(error, "PGM 头部不完整（缺高度）：" + path.string());
                return false;
            }
            const int parsed_height = std::atoi(token.c_str());
            if (!read_header_token(in, token)) {
                set_error(error, "PGM 头部不完整（缺 maxval）：" + path.string());
                return false;
            }
            const int maxval = std::atoi(token.c_str());

            if (parsed_width <= 0 || parsed_height <= 0) {
                set_error(error, "PGM 宽高非法：" + std::to_string(parsed_width) + "x" + std::to_string(parsed_height));
                return false;
            }
            if (maxval <= 0 || maxval > 65535) {
                set_error(error, "PGM 的 maxval 非法：" + std::to_string(maxval));
                return false;
            }

            // maxval 后面恰好一个空白分隔符；CRLF 要多吃一个 '\n'
            int separator = in.get();
            if (separator == '\r') {
                const int next = in.peek();
                if (next == '\n') {
                    in.get();
                }
            } else if (separator == std::char_traits<char>::eof()) {
                set_error(error, "PGM 在 maxval 之后就没有数据了：" + path.string());
                return false;
            }

            const std::size_t pixels = static_cast<std::size_t>(parsed_width) * static_cast<std::size_t>(parsed_height);
            const bool two_bytes = maxval > 255;
            std::vector<unsigned char> raw(two_bytes ? pixels * 2 : pixels);
            in.read(reinterpret_cast<char*>(raw.data()), static_cast<std::streamsize>(raw.size()));
            if (static_cast<std::size_t>(in.gcount()) != raw.size()) {
                set_error(error, "PGM 数据不完整（期望 " + std::to_string(raw.size()) + " 字节，读到 " +
                                     std::to_string(in.gcount()) + "）：" + path.string());
                return false;
            }

            width = parsed_width;
            height = parsed_height;
            data.assign(pixels, 0);
            int grey_count = 0;
            for (int y = 0; y < height; ++y) {
                const std::size_t image_row = static_cast<std::size_t>(height - 1 - y) * static_cast<std::size_t>(width);
                const std::size_t map_row = static_cast<std::size_t>(y) * static_cast<std::size_t>(width);
                for (int x = 0; x < width; ++x) {
                    const std::size_t index = image_row + static_cast<std::size_t>(x);
                    int sample = two_bytes
                                     ? ((static_cast<int>(raw[index * 2]) << 8) | static_cast<int>(raw[index * 2 + 1]))
                                     : static_cast<int>(raw[index]);
                    if (maxval != 255) {
                        sample = static_cast<int>(std::floor(static_cast<double>(sample) * 255.0 / maxval + 0.5));
                    }
                    sample = std::clamp(sample, 0, 255);
                    if (sample == static_cast<int>(kPixelUnknown)) {
                        ++grey_count;
                    }
                    data[map_row + static_cast<std::size_t>(x)] = pixel_to_value(
                        static_cast<std::uint8_t>(sample), meta.negate, meta.occupied_thresh, meta.free_thresh);
                }
            }
            if (unknown_pixels != nullptr) {
                *unknown_pixels = grey_count;
            }
            return true;
        }

        bool write_yaml(const std::filesystem::path& path, const MapMeta& meta, std::string* error) {
            std::ofstream out(path, std::ios::binary | std::ios::trunc);
            if (!out) {
                set_error(error, "打不开 YAML 文件（写入）：" + path.string());
                return false;
            }
            // 固定模板：10 行，origin 是块式列表（占位值，不解释）
            out << "image: " << meta.image << "\n"
                << "resolution: " << format_number(meta.resolution) << "\n"
                << "origin:\n"
                << "- 0.0\n"
                << "- 0.0\n"
                << "- 0.0\n"
                << "negate: " << (meta.negate ? 1 : 0) << "\n"
                << "occupied_thresh: " << format_number(meta.occupied_thresh) << "\n"
                << "free_thresh: " << format_number(meta.free_thresh) << "\n"
                << "mode: trinary\n";
            out.flush();
            if (!out) {
                set_error(error, "写 YAML 时出错：" + path.string());
                return false;
            }
            return true;
        }

        bool read_yaml(const std::filesystem::path& path, MapMeta& meta, std::string* error) {
            std::ifstream in(path, std::ios::binary);
            if (!in) {
                set_error(error, "打不开地图 YAML：" + path.string());
                return false;
            }

            bool seen_image = false;
            bool seen_resolution = false;
            bool seen_negate = false;
            bool seen_occupied = false;
            bool seen_free = false;
            std::string mode = "trinary";
            bool in_origin = false;

            std::string line;
            while (std::getline(in, line)) {
                if (!line.empty() && line.back() == '\r') {
                    line.pop_back();
                }
                const std::string trimmed = trim(line);
                if (trimmed.empty() || trimmed.front() == '#') {
                    continue;
                }
                if (in_origin) {
                    if (trimmed.front() == '-' || trimmed.front() == '[') {
                        continue; // origin 的列表项，跳过不解释
                    }
                    in_origin = false;
                }
                const auto colon = trimmed.find(':');
                if (colon == std::string::npos) {
                    set_error(error, "YAML 里这一行看不懂：" + trimmed);
                    return false;
                }
                const std::string key = trim(trimmed.substr(0, colon));
                const std::string value = unquote(trim(trimmed.substr(colon + 1)));

                if (key == "image") {
                    meta.image = value;
                    seen_image = true;
                } else if (key == "resolution") {
                    meta.resolution = std::atof(value.c_str());
                    seen_resolution = true;
                } else if (key == "negate") {
                    meta.negate = (value == "1" || value == "true");
                    seen_negate = true;
                } else if (key == "occupied_thresh") {
                    meta.occupied_thresh = std::atof(value.c_str());
                    seen_occupied = true;
                } else if (key == "free_thresh") {
                    meta.free_thresh = std::atof(value.c_str());
                    seen_free = true;
                } else if (key == "mode") {
                    mode = value;
                } else if (key == "origin") {
                    in_origin = value.empty();
                }
            }

            if (!seen_image || meta.image.empty()) {
                set_error(error, "YAML 里缺少 image 字段：" + path.string());
                return false;
            }
            if (!seen_resolution || !(meta.resolution > 0.)) {
                set_error(error, "YAML 里的 resolution 必须大于 0：" + path.string());
                return false;
            }
            if (mode != "trinary") {
                set_error(error, "YAML 的 mode 是 \"" + mode + "\"，本库只支持 trinary：" + path.string());
                return false;
            }
            if (!seen_negate) {
                meta.negate = false;
            }
            if (!seen_occupied) {
                meta.occupied_thresh = kOccupiedThresh;
            }
            if (!seen_free) {
                meta.free_thresh = kFreeThresh;
            }
            return true;
        }

    } // namespace detail
} // namespace rosmaster
