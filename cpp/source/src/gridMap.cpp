#include "rosmaster/gridMap.h"

#include <algorithm>
#include <cassert>
#include <sstream>
#include <utility>

#include "mapIo.h"

namespace rosmaster {

    GridMap::GridMap(int width, int height, double resolution) {
        assert(width > 0 && "GridMap 宽度必须大于 0");
        assert(height > 0 && "GridMap 高度必须大于 0");
        assert(resolution > 0. && "GridMap 分辨率必须大于 0");

        // release 下不崩：夹到合法值
        width_ = std::max(1, width);
        height_ = std::max(1, height);
        resolution_ = (resolution > 0.) ? resolution : 1.0;
        data_.assign(static_cast<std::size_t>(width_) * static_cast<std::size_t>(height_), UNKNOWN);
    }

    std::int8_t GridMap::get(int x, int y) const {
        assert(contains(x, y) && "GridMap::get 越界");
        if (!contains(x, y)) {
            return UNKNOWN;
        }
        return data_[static_cast<std::size_t>(y) * static_cast<std::size_t>(width_) + static_cast<std::size_t>(x)];
    }

    void GridMap::set(int x, int y, std::int8_t value) {
        assert(contains(x, y) && "GridMap::set 越界");
        if (!contains(x, y)) {
            return;
        }
        data_[static_cast<std::size_t>(y) * static_cast<std::size_t>(width_) + static_cast<std::size_t>(x)] =
            std::clamp<std::int8_t>(value, UNKNOWN, OCCUPIED);
    }

    int GridMap::count(std::int8_t value) const {
        return static_cast<int>(std::count(data_.begin(), data_.end(), value));
    }

    bool GridMap::save(const std::filesystem::path& yaml, std::string* error) const {
        std::filesystem::path yaml_path = yaml;
        std::filesystem::path pgm_path = yaml;
        pgm_path.replace_extension(".pgm");

        detail::MapMeta meta;
        meta.image = pgm_path.filename().u8string();
        meta.resolution = resolution_;

        if (!detail::write_pgm(pgm_path, width_, height_, data_, error)) {
            return false;
        }
        return detail::write_yaml(yaml_path, meta, error);
    }

    bool GridMap::load(const std::filesystem::path& yaml,
                       GridMap& out,
                       std::string* error,
                       std::string* warning) {
        detail::MapMeta meta;
        if (!detail::read_yaml(yaml, meta, error)) {
            return false;
        }

        std::filesystem::path image_path = std::filesystem::u8path(meta.image);
        if (image_path.is_relative()) {
            image_path = yaml.parent_path() / image_path;
        }

        int width = 0;
        int height = 0;
        int grey_pixels = 0;
        std::vector<std::int8_t> data;
        if (!detail::read_pgm(image_path, width, height, data, meta, &grey_pixels, error)) {
            return false;
        }

        if (warning != nullptr) {
            warning->clear();
            // 对标 Python 版的 RuntimeWarning：free_thresh 太大时灰色「未知」会被读成空闲
            if (meta.free_thresh > detail::kFreeThresh + 1e-9 && grey_pixels > 0) {
                std::ostringstream text;
                text << yaml.filename().string() << " 的 free_thresh=" << meta.free_thresh << "，会把图里 "
                     << grey_pixels
                     << " 个灰色（像素值 205，即「未知」）格子判定为空闲。这是 ROS 地图服务的规则"
                        "（occ < free_thresh 即空闲），本库按同样规则处理。如果希望这些格子保持「未知」，"
                        "请把 YAML 的 free_thresh 改成 ≤ "
                     << detail::kFreeThresh << "（例如 " << detail::kFreeThresh << "）。";
                *warning = text.str();
            }
        }

        GridMap loaded(width, height, meta.resolution);
        loaded.data() = std::move(data);
        out = std::move(loaded);
        return true;
    }

} // namespace rosmaster
