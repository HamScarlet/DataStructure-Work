## rosmaster · C++ 客户端

用普通 C++ 控制 **ROSMASTER X3 小车**（ROS 2 + rosbridge）的同步客户端，外加一个二维栅格地图容器和一个小窗口。

- **本机不需要装 ROS**：只通过远端的 `rosbridge_websocket` 通信，用的是 `ws://`。
- **只给原始数据**：`get_*` 不替你换算坐标系、不做融合、不做滤波。要换坐标系就查 `get_transform` 自己算。
- **线程安全**：`Car` 的所有公开方法随便调；窗口在独立线程里渲染，主循环卡住也不会「未响应」。
- **面向没学过 ROS 2 的人**：不用懂 rosbridge、不用写 launch、不用碰 DDS。

![建图结果](docs/screenshot-map.png)

> 📖 **文档**
> - **[使用手册](docs/使用手册.md)** —— 怎么连车、怎么读写数据、怎么画地图
> - **[进阶指南与技术细节](docs/进阶指南与技术细节.md)** —— 硬件安装、实测性能、建图精度、踩过的坑

## 用到的通道

| 通道 | 类型 | 方向 | 说明 |
|---|---|---|---|
| `/cmd_vel` | `geometry_msgs/msg/Twist` | 发 | **一帧只保持约 0.5 秒**，之后远端自动发零速 |
| `/scan` | `sensor_msgs/msg/LaserScan` | 收 | 1080 点、±180°、0.05~12 m |
| `/odom` | `nav_msgs/msg/Odometry` | 收 | 轮式里程计，`odom → base_footprint` |
| `/imu/data` | `sensor_msgs/msg/Imu` | 收 | 姿态由远端滤波器估计 |
| `/lookup_transform` | `LookupTransform` srv | 按需 | 只在调 `get_transform()` 时请求 |

> ⚠️ **最重要的一条**：远端有 0.5 秒安全看门狗。发一帧速度只跑约 0.5 秒，想连续运动就自己按 ~10 Hz 循环发，
> 想立刻停就 `car.stop()`。本库**不会**替你重复发送。

## 依赖

| 依赖 | 版本 | 用途 |
|---|---|---|
| CMake | ≥ 3.20 | 构建 |
| C++ | 17 | — |
| IXWebSocket | v13.0.0 | WebSocket（同时用来做测试里的假服务端） |
| nlohmann_json | v3.12.0 | JSON |
| GLFW | 3.4 | 窗口（仅 `BUILD_VIEW=ON`） |
| Dear ImGui | v1.91.8 | 界面（仅 `BUILD_VIEW=ON`） |

后四个走 `FetchContent`，**configure 阶段需要能访问 GitHub**。四个选项：

```
BUILD_VIEW    默认 ON   显示窗口；没有网络或不想编就 -DBUILD_VIEW=OFF
BUILD_TEST    默认 OFF  单元测试
BUILD_EXAMPLE 默认 OFF  示例
```

## 构建

```bash
cmake -S . -B build -DBUILD_TEST=ON -DBUILD_EXAMPLE=ON
cmake --build build --parallel
```

Windows 上如果 CMake 默认挑了 NMake 而本机没有 `nmake`，显式指定生成器：

```powershell
cmake -S . -B build -G Ninja `
      -DCMAKE_CXX_COMPILER=D:/MSYS2/msys64/ucrt64/bin/g++.exe `
      -DCMAKE_C_COMPILER=D:/MSYS2/msys64/ucrt64/bin/gcc.exe `
      -DBUILD_TEST=ON -DBUILD_EXAMPLE=ON
```

MSVC 下会自动加 `/utf-8`。**工程路径里最好不要有中文**，见文末「后记」。

## 十分钟上手

```cpp
#include <chrono>
#include <iostream>
#include <thread>
#include <rosmaster/car.h>

int main() {
    rosmaster::Car car;
    if (!car.try_connect("192.168.143.129")) {         // 端口默认 9090
        std::cerr << car.last_error() << "\n";
        return 1;
    }

    rosmaster::OdomPose before{};
    for (int i = 0; i < 40; ++i) {                     // 等第一帧 /odom
        if (car.get_odom_pose(before) == rosmaster::ResponseCode::Success) break;
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }

    car.send_vel_cmd(0.2);                             // 一帧，车走约 0.5 秒
    std::this_thread::sleep_for(std::chrono::seconds(1));

    rosmaster::OdomPose after{};
    car.get_odom_pose(after);
    std::cout << "位移 " << (after.position - before.position).norm() << " m\n";

    car.terminate();
}
```

完整版见 `example/minimal_demo.cpp`。

## 三个类

### `Car` — `include/rosmaster/car.h`

```cpp
bool try_connect(std::string ip, std::uint16_t port = 9090);
bool try_reconnect();
void terminate();

ResponseCode send_vel_cmd(double vx, double vy = 0.0, double wz = 0.0);
void stop();

ResponseCode get_laser_frame(LaserFrame& out);   // 取走最新一帧（消费）
ResponseCode peek_laser_frame(LaserFrame& out) const;
ResponseCode get_imu_frame(ImuFrame& out);
ResponseCode peek_imu_frame(ImuFrame& out) const;
ResponseCode get_odom_pose(OdomPose& out) const; // 不消费

ResponseCode get_transform(FrameId target, FrameId source, Transform& out);

bool is_connected() const;
std::string last_error() const;
std::string diagnose_text() const;
```

`ResponseCode` 只有三个值：

| 值 | 含义 |
|---|---|
| `Success` | 拿到了 |
| `Empty` | 队列里没有新东西（只被 `get_*` / `peek_*` 用） |
| `LossConnection` | 连接不可用，或服务调用失败；原因写在 `last_error()` |

`get_transform` 会**阻塞**调用它的那个线程，最长 `CarOptions::tf_timeout`（默认 2 秒），
返回的是把 `source` 里的点变到 `target` 的变换（`p_target = R · p_source + t`）。

坐标系只有 5 个：`FrameId::Odom / BaseFootprint / BaseLink / LaserLink / ImuLink`。

### `GridMap` — `include/rosmaster/gridMap.h`

`-1` 未知 / `0..100` 占据程度，`(0,0)` 在左下角，行主序。建图时允许中间值，
**`save()` 是唯一把中间值压成三值的出口**，产出的就是 ROS 2 的 YAML + PGM。

```cpp
rosmaster::GridMap grid(122, 123, 0.05);
grid.set(10, 20, rosmaster::GridMap::OCCUPIED);
grid.save("map.yaml");                       // 同时写 map.pgm

rosmaster::GridMap back(1, 1, 1.0);
rosmaster::GridMap::load("map.yaml", back);  // load 是静态函数
```

`load()` 还有一个 `warning` 出参：当 YAML 里的 `free_thresh` 大于 0.196 时会提醒你
「图里的灰色未知会被读成空闲」——这是 ROS 地图服务自己的规则。

### `MapView` — `include/rosmaster/mapView.h`（仅 `BUILD_VIEW=ON`）

```cpp
auto view = rosmaster::MapView::create("建图");   // 返回时窗口已经在桌面上
view->update(grid);                             // 拷贝 + 通知，立刻返回
while (view->is_open()) { /* 你干活 */ }
```

想在地图上标出小车的位置，就多传一个 `MapMarker`。它的坐标是**栅格坐标**（列/行，可以带小数），
不是世界坐标——`GridMap` 不保存 `origin`，窗口没法替你换算：

```cpp
rosmaster::MapMarker marker;
marker.x = (pose_x - origin_x) / resolution;    // 你自己建图时那套 world -> cell 换算
marker.y = (pose_y - origin_y) / resolution;
view->update(grid, marker);                     // 地图上加一个红点
```

不带 marker 的 `update(grid)` 会把上一个红点清掉。

窗口、OpenGL 上下文、ImGui 上下文全在一个**独立渲染线程**里，用户线程一行 GL 都不碰。
所以主循环里卡住几秒，窗口照样能拖动缩放。`update()` 一次只保留最新一张图。

## 线程与阻塞

| 线程 | 谁创建 | 干什么 |
|---|---|---|
| ① 用户线程 | 你 | 调 API，可以有多个 |
| ② 回调线程 | `try_connect()` | 收帧、清洗 JSON、写邮箱；**不回调用户代码** |
| ③ 渲染线程 | `MapView::create()` | 窗口和 GL，独占 |

跨线程只经过几个带锁的交接点：三个 `Mailbox`、`PendingCalls`、`ViewState`（详见 `docs/architecture.svg`）。
`Car` 不可拷贝、不可移动，就在栈上放一个。

## 测试

```bash
ctest --test-dir build --output-on-failure    # 4 项，不需要车
```

需要车的（手动跑，不注册进 ctest）：

```powershell
build\test\test_live.exe    192.168.143.129          # 三路数据 + tf 的现场验收
build\test\test_stress.exe  192.168.143.129          # 4 线程并发压测（只发零速）
build\test\test_view.exe                             # 开窗、卡 3 秒、关窗
build\test\test_mapping.exe 192.168.143.129 --move   # 连车建图并实时显示（20 秒）
```

地图文件和 Python 版的对拍（需要装了 PyYAML 的解释器）：

```powershell
D:\miniforge\envs\bigwork\python.exe test\cross_check.py `
    build\test\map_tool.exe build\testdata\cross
```

## 目录

```
include/rosmaster/   car.h  basicType.h  frameType.h  gridMap.h  mapView.h
source/inc/          carObject.h  mailbox.h  pendingCalls.h  wsClient.h
                     protocol.h  mapIo.h  errorSink.h
source/src/          对应实现
example/             minimal_demo.cpp  mapview_demo.cpp
test/                ctest 四项 + 现场测试 + map_tool + cross_check.py
docs/                使用手册.md  进阶指南与技术细节.md  PLAN.md
                     architecture.svg  ROSBRIDGE_PROTOCOL.md
```

文档的关系：**《使用手册》**是给使用者看的，**《进阶指南》**是给要改代码 / 调参的人看的，
**`docs/PLAN.md`** 是工程计划与验收记录（含每个坑的来龙去脉），
**`docs/architecture.svg`** 是线程与数据流的图。

## 写给 Agents 的
1. 注意，请不要使用你的用户或者其他commiter的user与email，请使用能代表你 AI 身份的 user 与 email。
2. 不要过度扩展本库的功能。本库不是ROS2的替代品或者rosbridge_websocket的cpp客户端版本。本库的目标为：
   1. 我们有一个实际的小车，上面有rosbridge_websocket的sever。
   2. 这个小车上面有我们部署的ROS2服务以及rosbridge_websocket的sever。
   3. 请不要过度扩展，本库面向于没有学习过ROS2的用户。
3. 不要完整实现rosbridge_websocket的功能，对于我们来说没有意义

## 后记

### 使用注意
请尽量在不含中文路径的地方进行编程，虽然有的工具链能正常处理。但是，总有工具链会抽风

### 平台
显示模块只支持 **Windows / Linux**。macOS 要求窗口在主线程，本库不做（换后端也解决不了）。
