#pragma once

/*
 * 一个只负责"把栅格地图显示出来"的窗口。
 *
 * 设计要点（PLAN §3 / §4.1）：
 *   - 窗口、GL 上下文、ImGui 上下文全部活在一个**独立的渲染线程**里，
 *     从 create() 到析构都由那个线程独占。用户线程一行 GL 都不碰。
 *   - create() **同步**：返回时窗口已经出现在桌面上（内部等渲染线程就绪）。
 *   - update() 只做"拷贝一份 + 通知"，立刻返回，不阻塞、不碰 GL。
 *     所以用户主循环里卡住 3 秒，窗口照样能拖动缩放。
 *
 * 平台：Windows / Linux。macOS 要求窗口在主线程，本库不做。
 */

#include <memory>
#include <string>

#include "rosmaster/gridMap.h"

namespace rosmaster {

    /*
     * 窗口上要额外画的一个点（默认用来标小车）。
     *
     * 坐标是**栅格坐标**，不是世界坐标：(0,0) 是左下角那一格的左下角，
     * x 向右、y 向上，可以带小数。
     *
     * 为什么不用世界坐标：GridMap 故意不保存 origin（那是 YAML 的格式占位符），
     * 窗口没法把世界坐标换算成格子。调用方本来就有自己建图时的那套
     * world -> cell 换算，直接传进来最省事。
     */
    struct MapMarker {
        double x = 0.0;
        double y = 0.0;
        float radius_cells = 1.5f;  // 半径，单位是格
    };

    class MapView {
    public:
        /*
         * 创建窗口。成功返回句柄；失败返回 nullptr，原因写进 *error。
         * 渲染线程内部再起，调用方可以在任意线程调用本函数。
         */
        static std::unique_ptr<MapView> create(std::string title = "地图", std::string* error = nullptr);

        ~MapView();

        MapView(const MapView&) = delete;
        MapView& operator=(const MapView&) = delete;

        // 交一张新地图上去（不带标记）。拷贝完就返回；同一帧里多次调用只有最后一次生效。
        void update(const GridMap& grid);

        // 同上，额外在地图上画一个红点（通常就是小车的位置）。
        void update(const GridMap& grid, const MapMarker& marker);

        // 用户点了窗口的 × 之后变成 false
        bool is_open() const;

        // 主动关闭（幂等）。析构时也会自动调用。
        void close();

    private:
        struct Impl;
        explicit MapView(std::unique_ptr<Impl> impl);

        std::unique_ptr<Impl> impl_;
    };

} // namespace rosmaster
