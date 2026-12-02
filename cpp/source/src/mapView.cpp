#include "rosmaster/mapView.h"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <mutex>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <GLFW/glfw3.h>

#include "imgui.h"
#include "imgui_impl_glfw.h"
#include "imgui_impl_opengl3.h"

namespace rosmaster {

    struct MapView::Impl {
        std::thread thread;
        std::mutex mu;
        std::condition_variable cv;

        bool ready = false;   // 渲染线程已完成初始化（成功或失败）
        bool ok = false;      // 初始化是否成功
        std::string error{};
        bool quit = false;
        std::atomic<bool> window_open{false};

        std::shared_ptr<GridMap> pending{};  // 待上传的地图快照
        bool dirty = false;
        MapMarker pending_marker{};   // 跟着地图一起交接
        bool pending_has_marker = false;

        // 渲染线程自己持有的"当前显示"状态
        MapMarker marker{};
        bool has_marker = false;

        GLFWwindow* window = nullptr;
        unsigned int texture = 0;
        int texture_width = 0;
        int texture_height = 0;
        std::string title{};

        void run();
        void finish_ready(bool success, std::string message);
        bool setup_font(ImGuiIO& io);
        void upload(const GridMap& grid);
        void draw();
        void teardown();
    };

    namespace {
        // 三值 -> RGBA（黑占据 / 浅灰空闲 / 中灰未知），与 Python 版显示配色一致
        void classify(std::int8_t value, unsigned char* rgba) {
            if (value < 0) {
                rgba[0] = rgba[1] = rgba[2] = 128;
            } else if (value >= 100) {
                rgba[0] = rgba[1] = rgba[2] = 0;
            } else if (value == 0) {
                rgba[0] = rgba[1] = rgba[2] = 240;
            } else {
                // 中间值：按占用度在浅灰和黑之间插值，能看出建图的"灰度"
                const double t = static_cast<double>(value) / 100.0;
                const auto channel = static_cast<unsigned char>(240.0 * (1.0 - t));
                rgba[0] = rgba[1] = rgba[2] = channel;
            }
            rgba[3] = 255;
        }
    } // namespace

    // ---------------------------------------------------------------- 渲染线程

    bool MapView::Impl::setup_font(ImGuiIO& io) {
        // 中文界面：优先微软雅黑，其次黑体/宋体，最后退回默认字体（只有 ASCII）
        const char* candidates[] = {
            "C:/Windows/Fonts/msyh.ttc",
            "C:/Windows/Fonts/msyhl.ttc",
            "C:/Windows/Fonts/simhei.ttf",
            "C:/Windows/Fonts/simsun.ttc",
        };
        const ImWchar* ranges = io.Fonts->GetGlyphRangesChineseSimplifiedCommon();
        for (const char* path : candidates) {
            ImFontConfig config;
            config.FontNo = 0;      // .ttc 取第 0 个字面
            config.OversampleH = 2;
            config.PixelSnapH = true;
            if (io.Fonts->AddFontFromFileTTF(path, 18.0f, &config, ranges) != nullptr) {
                return true;
            }
        }
        io.Fonts->AddFontDefault();
        return false;
    }

    void MapView::Impl::finish_ready(bool success, std::string message) {
        {
            std::lock_guard<std::mutex> lock(mu);
            ready = true;
            ok = success;
            error = std::move(message);
        }
        cv.notify_all();
    }

    void MapView::Impl::upload(const GridMap& grid) {
        const int width = grid.width();
        const int height = grid.height();
        if (width <= 0 || height <= 0) {
            return;
        }

        std::vector<unsigned char> pixels(static_cast<std::size_t>(width) * static_cast<std::size_t>(height) * 4);
        for (int y = 0; y < height; ++y) {
            for (int x = 0; x < width; ++x) {
                const std::size_t offset = (static_cast<std::size_t>(y) * static_cast<std::size_t>(width) +
                                            static_cast<std::size_t>(x)) * 4;
                classify(grid.get(x, y), &pixels[offset]);
            }
        }

        glBindTexture(GL_TEXTURE_2D, texture);
        if (width != texture_width || height != texture_height) {
            texture_width = width;
            texture_height = height;
            glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
            glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
            glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, width, height, 0, GL_RGBA, GL_UNSIGNED_BYTE, pixels.data());
        } else {
            glTexSubImage2D(GL_TEXTURE_2D, 0, 0, 0, width, height, GL_RGBA, GL_UNSIGNED_BYTE, pixels.data());
        }
        glBindTexture(GL_TEXTURE_2D, 0);
    }

    void MapView::Impl::draw() {
        const ImGuiViewport* viewport = ImGui::GetMainViewport();
        ImGui::SetNextWindowPos(viewport->WorkPos);
        ImGui::SetNextWindowSize(viewport->WorkSize);
        ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(0.0f, 0.0f));
        ImGui::Begin("##map",
                     nullptr,
                     ImGuiWindowFlags_NoTitleBar | ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoMove |
                         ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse |
                         ImGuiWindowFlags_NoCollapse | ImGuiWindowFlags_NoBringToFrontOnFocus);

        const ImVec2 available = ImGui::GetContentRegionAvail();
        if (texture != 0 && texture_width > 0 && texture_height > 0 && available.x > 1.0f && available.y > 1.0f) {
            // 等比缩放并居中；地图 y=0 在下，所以 V 轴翻过来
            const float scale = std::min(available.x / static_cast<float>(texture_width),
                                         available.y / static_cast<float>(texture_height));
            const ImVec2 size(static_cast<float>(texture_width) * scale, static_cast<float>(texture_height) * scale);
            const ImVec2 offset((available.x - size.x) * 0.5f, (available.y - size.y) * 0.5f);
            ImGui::SetCursorPos(ImVec2(ImGui::GetCursorPosX() + offset.x, ImGui::GetCursorPosY() + offset.y));
            const ImVec2 image_pos = ImGui::GetCursorScreenPos();
            // ImGui 1.91 的 ImTextureID 是整数类型（1.92 起才换成 ImTextureRef）
            ImGui::Image(static_cast<ImTextureID>(texture), size, ImVec2(0.0f, 1.0f), ImVec2(1.0f, 0.0f));

            if (has_marker && texture_width > 0 && texture_height > 0) {
                // 栅格坐标 -> 屏幕坐标：(x, y) 是格子索引，格子中心在 +0.5 处
                const float cell_width = size.x / static_cast<float>(texture_width);
                const float cell_height = size.y / static_cast<float>(texture_height);
                const ImVec2 center(image_pos.x + static_cast<float>(marker.x + 0.5) * cell_width,
                                    image_pos.y + static_cast<float>(texture_height - 1 - marker.y + 0.5) * cell_height);
                const float radius = std::max(2.0f, marker.radius_cells * cell_width);
                ImDrawList* draw_list = ImGui::GetWindowDrawList();
                draw_list->AddCircleFilled(center, radius, IM_COL32(235, 60, 60, 255));
                draw_list->AddCircle(center, radius, IM_COL32(255, 255, 255, 220), 0, 1.5f);
            }
        } else {
            ImGui::TextUnformatted("等待地图数据…");
        }
        ImGui::End();
        ImGui::PopStyleVar();
    }

    void MapView::Impl::teardown() {
        if (!ImGui::GetCurrentContext()) {
            if (window != nullptr) {
                glfwDestroyWindow(window);
                window = nullptr;
            }
            glfwTerminate();
            return;
        }
        if (texture != 0) {
            glDeleteTextures(1, &texture);
            texture = 0;
        }
        ImGui_ImplOpenGL3_Shutdown();
        ImGui_ImplGlfw_Shutdown();
        ImGui::DestroyContext();
        if (window != nullptr) {
            glfwDestroyWindow(window);
            window = nullptr;
        }
        glfwTerminate();
    }

    void MapView::Impl::run() {
        if (glfwInit() == GLFW_FALSE) {
            finish_ready(false, "glfwInit 失败（没有可用的显示环境？）");
            return;
        }

        glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 3);
        glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 0);
        window = glfwCreateWindow(720, 640, title.c_str(), nullptr, nullptr);
        if (window == nullptr) {
            glfwTerminate();
            finish_ready(false, "创建窗口失败：这台机器没有可用的 OpenGL 3.0 上下文");
            return;
        }

        glfwMakeContextCurrent(window);
        glfwSwapInterval(1);

        IMGUI_CHECKVERSION();
        ImGui::CreateContext();
        ImGuiIO& io = ImGui::GetIO();
        io.IniFilename = nullptr;  // 不要往用户目录写 imgui.ini
        setup_font(io);
        ImGui::StyleColorsDark();
        ImGui_ImplGlfw_InitForOpenGL(window, true);
        ImGui_ImplOpenGL3_Init("#version 130");

        glGenTextures(1, &texture);

        window_open = true;
        finish_ready(true, "");

        while (true) {
            std::shared_ptr<GridMap> snapshot;
            {
                std::unique_lock<std::mutex> lock(mu);
                cv.wait_for(lock, std::chrono::milliseconds(16), [this] { return dirty || quit; });
                if (quit) {
                    break;
                }
                if (dirty && pending) {
                    snapshot = pending;
                    dirty = false;
                    marker = pending_marker;
                    has_marker = pending_has_marker;
                }
            }

            if (snapshot) {
                upload(*snapshot);
            }

            glfwPollEvents();
            if (glfwWindowShouldClose(window) != 0) {
                window_open = false;
                break;
            }

            ImGui_ImplOpenGL3_NewFrame();
            ImGui_ImplGlfw_NewFrame();
            ImGui::NewFrame();
            draw();
            ImGui::Render();

            int framebuffer_width = 0;
            int framebuffer_height = 0;
            glfwGetFramebufferSize(window, &framebuffer_width, &framebuffer_height);
            glViewport(0, 0, framebuffer_width, framebuffer_height);
            glClearColor(0.11f, 0.11f, 0.13f, 1.0f);
            glClear(GL_COLOR_BUFFER_BIT);
            ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());
            glfwSwapBuffers(window);
        }

        teardown();
        window_open = false;
    }

    // ---------------------------------------------------------------- 对外接口

    MapView::MapView(std::unique_ptr<Impl> impl) : impl_(std::move(impl)) {}

    std::unique_ptr<MapView> MapView::create(std::string title, std::string* error) {
        auto impl = std::unique_ptr<Impl>(new Impl());
        impl->title = std::move(title);
        Impl* raw = impl.get();
        raw->thread = std::thread([raw] { raw->run(); });

        bool ready = false;
        bool ok = false;
        std::string message;
        {
            std::unique_lock<std::mutex> lock(raw->mu);
            ready = raw->cv.wait_for(lock, std::chrono::seconds(15), [raw] { return raw->ready; });
            ok = raw->ok;
            message = raw->error;
        }

        if (!ready) {
            {
                std::lock_guard<std::mutex> lock(raw->mu);
                raw->quit = true;
            }
            raw->cv.notify_all();
            if (raw->thread.joinable()) {
                raw->thread.join();
            }
            if (error != nullptr) {
                *error = "创建窗口超时（15 秒）";
            }
            return nullptr;
        }
        if (!ok) {
            if (raw->thread.joinable()) {
                raw->thread.join();
            }
            if (error != nullptr) {
                *error = message;
            }
            return nullptr;
        }
        return std::unique_ptr<MapView>(new MapView(std::move(impl)));
    }

    MapView::~MapView() {
        close();
    }

    void MapView::update(const GridMap& grid) {
        if (!impl_) {
            return;
        }
        auto snapshot = std::make_shared<GridMap>(grid);
        {
            std::lock_guard<std::mutex> lock(impl_->mu);
            impl_->pending = std::move(snapshot);
            impl_->dirty = true;
            impl_->pending_has_marker = false;  // 不带标记的调用会把红点清掉
        }
        impl_->cv.notify_all();
    }

    void MapView::update(const GridMap& grid, const MapMarker& marker) {
        if (!impl_) {
            return;
        }
        auto snapshot = std::make_shared<GridMap>(grid);
        {
            std::lock_guard<std::mutex> lock(impl_->mu);
            impl_->pending = std::move(snapshot);
            impl_->pending_marker = marker;
            impl_->pending_has_marker = true;
            impl_->dirty = true;
        }
        impl_->cv.notify_all();
    }

    bool MapView::is_open() const {
        return impl_ && impl_->window_open.load();
    }

    void MapView::close() {
        if (!impl_) {
            return;
        }
        {
            std::lock_guard<std::mutex> lock(impl_->mu);
            impl_->quit = true;
        }
        impl_->cv.notify_all();
        if (impl_->thread.joinable()) {
            impl_->thread.join();
        }
        impl_->window_open = false;
    }

} // namespace rosmaster
