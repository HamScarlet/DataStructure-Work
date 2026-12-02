# rosmaster C++ 客户端 · 工程计划

> 本文是 C++ 客户端（`cpp_client/`）的实现计划与验收标准。
> 对标实现：`python_client/rosmaster-client-0.3.0-src/rosmaster-client-0.3.0`（已投入使用，0.3.0）。
> 架构图见 [architecture.svg](architecture.svg)，rosbridge 协议见 [ROSBRIDGE_PROTOCOL.md](ROSBRIDGE_PROTOCOL.md)。
>
> **本版（2026-11-30）**：按评审结论改了 5 处（M1–M5），新增 §3.1 线程安全契约 和 §4.1.1 连接序列，
> 另外补齐了原文没定义的行为（未连接、重复连接、断线、越界、重连后的邮箱等）。
> §10 是「本版替你做的决定」，不同意直接划掉。

---

## 1. 目标与边界

### 目标
给**没有学过 ROS 2** 的使用者一个普通 C++ 库：能连上远端小车、发速度、读雷达/里程计/IMU、查坐标变换、建栅格地图、把地图显示出来。本机不需要装 ROS。

### 边界（不做）
- 不做 rosbridge_websocket 的完整实现。只用四个 op：`subscribe` / `advertise` + `publish` / `call_service`。
- 不做坐标变换、不做传感器融合、不做滤波。`get_*` 只把远端数值原样交出去。
- **不订阅 `/tf` / `/tf_static`。** 坐标变换只走 `/lookup_transform` 服务（Python 版从没碰过 `/tf`，C++ 也不碰）。
- 不管理世界坐标。`GridMap` 的 `origin` 只是写文件时的占位符。
- 不替用户发速度。远端看门狗 0.5 秒是远端行为，库**不会**自动重发 `/cmd_vel`。

---

## 2. 实测事实（写代码前已核对）

两台实例的观测，供实现和测试参考。

| 项 | 旧实例 192.168.143.128 | 新实例 192.168.143.129 |
|---|---|---|
| `/lookup_transform` | **不存在**（117 条服务里 0 条含 tf） | **存在**，节点 `/tf_lookup_service`（124 条服务） |
| `/scan` | 1080 点，±3.14159，0.005823，0.05~12 m | 同左，6.65 Hz |
| `/imu/data` | 有 | 9.26 Hz |
| `/odom` | 有 | 9.09 Hz |
| `/tf`、`/tf_static` | 有（**不使用**） | 有（**不使用**） |

### 2.1 帧结构

- `header.stamp` 是 **ROS 2 风格** `{"sec":…, "nanosec":…}`，不是 `secs/nsecs`。
- `/scan` 多带一个 `intensities[1080]`；`frame_id = "laser_link"`。
- `/odom`：`header.frame_id="odom"`、`child_frame_id="base_footprint"`、`pose.pose`、`pose.covariance[36]`、`twist`。
- `/imu/data`：三个 9 元协方差都在；`frame_id="imu_link"`；`orientation.x≈-0.9997`（物理倒装）。

### 2.2 `/lookup_transform` 回包（**关键**）

成功：

```json
{"op":"service_response","service":"/lookup_transform","result":true,"id":"tf1",
 "values":{"success":true,"error_code":0,"error":"",
   "transform":{
     "header":{"stamp":{"sec":0,"nanosec":0},"frame_id":"base_link"},
     "child_frame_id":"laser_link",
     "transform":{"translation":{"x":0.043,"y":0.0,"z":0.11},
                  "rotation":{"x":0.0,"y":0.0,"z":1.0,"w":6.123233995736766e-17}}}}}
```

失败（帧名不认识）：

```json
{"op":"service_response","service":"/lookup_transform","result":true,"id":"tf3",
 "values":{"success":false,"error_code":1,
   "error":"Allowed frames: base_footprint, base_link, imu_link, laser_link, odom",
   "transform":{"header":{"stamp":{"sec":0,"nanosec":0},"frame_id":""},
                "child_frame_id":"",
                "transform":{"translation":{"x":0.0,"y":0.0,"z":0.0},
                             "rotation":{"x":0.0,"y":0.0,"z":0.0,"w":1.0}}}}}
```

八条必须照做的规则：

1. **`result` 只代表「这次服务调用成功」，语义结果在 `values.success`。** 服务端报错时（`error_code` 非 0，例如 TF 还没起来）`result` 仍然是 `true`。
2. **失败时 `values.transform` 依然存在**：`translation` 全零、`rotation` 是**单位四元数**（`w = 1`，不是全零）、两个 `frame_id` 都是空字符串。不能用「有没有 transform」判成败。
3. **`header.frame_id` = target，`child_frame_id` = source**；方向是 `p_target = R · p_source + t`。
4. 四元数 `rotation.w` 是 `6.12e-17` 而不是精确 `0`，**不要写等值比较**。
5. **成功回包要校验方向**：`header.frame_id == target` 且 `child_frame_id == source`，不匹配按失败处理——远端把方向搞反时能立刻发现，而不是把逆变换当正变换用。
6. **`header.stamp` 不总是 0**：纯静态段（`base_link ← laser_link`）是 `{0, 0}`；含动态段的（`odom ← base_link`）是当前仿真时间。不要拿 `stamp == 0` 当任何判据。
7. **`FrameId` 只有 5 个值，正好等于服务端的 `Allowed frames`**，所以公开 API 上构造不出非法帧名。但服务端仍会返回 `success=false`——TF 刚启动、变换还没发布时就是这条路径。解析层必须处理。
8. **兜底**：`values` 不是对象、或缺 `success` 字段，一律按失败处理，不要默认成功。

服务已经沿坐标链合成好整条路径（`odom ← base_link` 的 `z` 是 `0.0714`，即 `base_footprint→base_link` 的静态偏移），客户端**不需要**自己拼。

> **复核记录**：上述三份回包已在 `192.168.143.129` 上逐字段复核通过；`/rosapi/services` 共 124 条，服务节点为 `/tf_lookup_service`。

### 2.3 服务不存在时的回包

```json
{"op":"service_response","service":"/lookup_transform",
 "values":"Service /lookup_transform does not exist","result":false,"id":"x"}
```

注意此时 `values` 是**字符串**而不是对象——解析层要能同时吃这两种形态。

### 2.4 其它

- `/scan` 里**没有**观察到 `inf` / `NaN` / `null`。清洗层保留，但属于防御性措施。
- 普通 `subscribe` 就能收到 `/scan`，**不需要** `qos` 字段（部署里有 `/scan_qos_relay` 节点处理了那边的问题）。

> 已知观测的一次误判：早期探针用子串匹配 topic 名，而 rosbridge 会把 `/` 转义成 `\/`，导致 `/imu/data` 永远匹配不上，误报「IMU 0 帧」。
> 以 Python 客户端实测为准。同时**不排除**当时 IMU 尚未启动的可能，所以 IMU 要列为阶段 1 的冒烟项。

---

## 3. 架构

**3 条常驻线程，跨线程只经过下面这几个加锁对象，除此之外不共享任何状态。** 详见 [architecture.svg](architecture.svg)。

> 图里画的是 5 个**数据**交接点。另有一个 `ErrorSink`（`mutex` + `string`）：① 和 ② 都往同一份里写错误文本，只供 `last_error()` 读，不是数据通道，所以图上没画。

| 线程 | 谁创建 | 存在期 | 禁止事项 |
|---|---|---|---|
| ① 用户主线程 | 用户 | 全程 | 无限制（可多线程，见 §3.1） |
| ② IXWebSocket 回调线程 | `try_connect()` 内部（库自己起） | 连接期间 | 绝不调用用户代码 |
| ③ 渲染线程（每个 `MapView` 一条） | `MapView::create()` | 句柄存活期 | 唯一的 GL / ImGui 调用者 |

跨线程交接点：

| 对象 | 写方 | 读方 | 同步 |
|---|---|---|---|
| `Mailbox<LaserFrame>` / `<ImuFrame>` / `<OdomPose>` | ② | ① | 每块一把 `std::mutex` |
| `PendingCalls`（`id` → 一次服务请求） | ① 登记、② 唤醒 | ① 等待 | `mutex` + `condition_variable` |
| `MapView::ViewState` | ①（`update`） | ③ | `mutex` + `condition_variable` |

**断线时的规则**（本版定）：**不唤醒**。清空整张 `PendingCalls`，正在等的线程按自己的 `tf_timeout` 超时失败返回；迟到的 `service_response` 按 `id` 查不到就丢弃。代价是一次断线后 `get_transform` 最多白等 2 秒，换来没有锁竞态。

`get_transform` 阻塞的是**调用它的那个线程**，③ 照常刷新，所以**窗口不会假死**。

### 3.1 线程安全契约（本版新增）

`Car` 的**所有公开方法都可以从任意线程调用，包括并发**。不是"禁止跨线程"，而是"跨线程也安全"。

实现方式：

- `Car` 内部只持有一个 `std::shared_ptr<CarObject>`；每个方法入口先在锁内取一份快照，再用快照干活。生命周期由 `shared_ptr` 的引用计数保证。
- `try_connect()` 先在局部把新的 `CarObject` 构造好、连上，成功后再整体替换 `state_`；`terminate()` 换成空指针。旧对象由最后一个持有快照的线程用完析构——正在发指令的线程不会踩到已销毁的连接。
- `Mailbox` / `PendingCalls` / `MapView::ViewState` 各自带锁，互不相关。
- `last_error()` 加锁读写，任意线程可调。
- `MapView` 的 `update()` / `is_open()` / `close()` 同样线程安全：内部只有 `ViewState` 一把锁 + 一个原子退出标志，`update()` 里不做任何会阻塞的事。
- 代价：`Car` **不可拷贝、不可移动**（内部有 `mutex`）。用法就是栈上一个局部对象。

**线程安全 ≠ 建议多线程。** `get_transform()` 仍然会阻塞**调用它的那个线程**最多 `tf_timeout`（默认 2 秒），这是接口语义，不是线程安全问题。显示窗口不受影响，因为渲染在 ③。

平台边界：显示模块支持 Windows / Linux。macOS 强制窗口在主线程，**不做**（不换后端也解决不了）。

---

## 4. 类、接口、位置

### 4.1 公开（`include/rosmaster/`）

#### `Car` — `car.h` / `source/src/car.cpp`
唯一入口，RAII + pimpl。对标 `RobotClient`。

```cpp
struct Topics {                       // 对标 Python 的 Topics
    std::string scan       = "/scan";
    std::string odom       = "/odom";
    std::string imu        = "/imu/data";
    std::string cmd        = "/cmd_vel";
    std::string tf_service = "/lookup_transform";
};

struct CarOptions {                   // 对标 RobotClient 的构造参数
    Topics topics{};
    double connect_timeout = 5.0;
    double settle          = 0.3;
    double tf_timeout      = 2.0;
    int    queue_length    = 10;
};

class Car {
public:
    Car();
    explicit Car(const CarOptions& options);
    ~Car();
    Car(const Car&) = delete;  Car& operator=(const Car&) = delete;
    Car(Car&&) = delete;       Car& operator=(Car&&) = delete;

    bool try_connect(std::string ip, uint16_t port = 9090);
    bool try_reconnect();
    void terminate();

    ResponseCode send_vel_cmd(double vx, double vy = 0.0, double wz = 0.0);
    void stop();

    ResponseCode get_laser_frame(LaserFrame& out);
    ResponseCode peek_laser_frame(LaserFrame& out) const;
    ResponseCode get_imu_frame(ImuFrame& out);
    ResponseCode peek_imu_frame(ImuFrame& out) const;
    ResponseCode get_odom_pose(OdomPose& out) const;
    ResponseCode get_transform(FrameId target, FrameId source, Transform& out);

    bool is_connected() const;
    std::string last_error() const;
    std::string diagnose_text() const;
private:
    CarOptions options_;
    std::shared_ptr<ErrorSink> error_sink_;    // Car 构造时建一次，跨重连存活
    mutable std::mutex mu_;                    // 只保护 state_ 这个指针
    std::shared_ptr<CarObject> state_;         // 空 = 未连接
    std::string last_ip_;
    std::uint16_t last_port_ = 9090;
};
```

`ErrorSink` 是私有小结构（`mutex` + `string`），`Car` 和 `CarObject` 都往同一份里写错误文本。这样 `terminate()` 之后 `last_error()` 仍然拿得到上一次失败的原因。

语义（照 Python）：

| 方法 | 语义 |
|---|---|
| `try_connect(ip, port)` | 阻塞到握手完成，最长 `connect_timeout`；成功后再按 §4.1.1 发 4 条订阅/广告。**已连接时直接返回 `false`**（`last_error()` 写 `already connected`），要换连接先 `terminate()` |
| `try_reconnect()` | 先 `terminate()`，再用上次的 ip/port 连；成功后重发 §4.1.1 那 4 条。**从没连过 → 返回 `false`**。邮箱**保留**最后一帧（`received_at` 不刷新，所以能看出数据陈旧）；`PendingCalls` 清空 |
| `terminate()` | 断开并清理，幂等；邮箱保留最后帧；之后 `is_connected()` 为 false |
| `get_laser_frame` / `get_imu_frame` | **消费**最新帧；没有新帧 → `Empty`；未连接 → `LossConnection` |
| `peek_laser_frame` / `peek_imu_frame` | 不消费；返回**最近收到的**那一帧，即使它已经被 `get_*` 取走过（`Mailbox` 内部保留 pending / last 两份，对标 Python 的 `_pending_scan` / `_last_scan`） |
| `get_odom_pose` | **不消费**，永远给最新；从没收到过 → `Empty`；未连接 → `LossConnection` |
| `get_transform` | **阻塞**，服务往返，最长 `tf_timeout`；只有 `Success` / `LossConnection`，**永远不返回 `Empty`**；未连接 → 立刻 `LossConnection`，不等超时 |
| `send_vel_cmd` | 非阻塞；未连接 → `LossConnection`；非有限值 debug 下 `assert`，release 下不发并返回 `LossConnection` |
| `stop()` | `send_vel_cmd(0,0,0)` |
| `is_connected()` | 当前 ws 是否处于连接状态（任意线程可调） |
| `last_error()` | 最近一次失败的说明文本，带原因；成功路径不清空前一次的文本 |

`ResponseCode::Empty` 的含义只有一个：**「队列里没有新东西」**。只被 `get_*` / `peek_*` 用来表示「还没收到」或「已经取走」，`get_transform` 和 `send_vel_cmd` 不使用它。

### 4.1.1 连接序列

`try_connect()` 握手成功后、`settle` 之前，按顺序发出四条：

1. `subscribe` `/scan` — `sensor_msgs/msg/LaserScan`
2. `subscribe` `/odom` — `nav_msgs/msg/Odometry`
3. `subscribe` `/imu/data` — `sensor_msgs/msg/Imu`
4. `advertise` `/cmd_vel` — `geometry_msgs/msg/Twist`

发完这四条后 sleep `settle` 秒（默认 0.3），给 DDS 留发现时间——照 Python 版的做法，避免第一条 `/cmd_vel` 丢掉。

**不依赖**「publish 时服务端自动广告」——那是协议里的可选分支，不同 rosbridge 版本行为不一致。

`/lookup_transform` **不在连接时请求**，第一次调用 `get_transform()` 才发。`tf_timeout` 从发出请求开始计时。

话题名与服务名全部来自 `CarOptions::topics`，默认值见 §4.1 的 `Topics`。

#### 基础类型 — `basicType.h` / `basicType.cpp`
`Vector3`（沿用现有实现）、`Quat`（新增：乘法、共轭、旋转向量、归一化）、`Transform{translation, rotation}`、`FrameId`（5 个，沿用）、`ResponseCode`（`Success` / `LossConnection` / `Empty`，沿用）。
`Vector3` / `Quat` / `Transform` 都是**可默认构造的聚合体**（成员带默认值），这样用户能直接 `rosmaster::Transform tf;`。

#### 帧结构 — `frameType.h`
纯数据，沿用现有三个结构；每个加 `double stamp`、`double received_at`。`ImuFrame` 另外补一个 `Quat orientation`。
`received_at` 用 `std::chrono::steady_clock` 换算成秒（`double`）；`stamp` 是**消息头时间（仿真时间）**，两者语义不同，别混。
`static constexpr FrameId frame_id` 保留，**不加字符串字段**（线上字符串只出现在 tf 请求里，用 `.cpp` 内私有映射）。
协方差数组、`intensities`、`child_frame_id` 一律**读但丢弃**，不进结构体。

#### `GridMap` — `gridMap.h` / `source/src/gridMap.cpp`
对标 `rosmaster_gridmap.core`。

```cpp
class GridMap {
public:
    static constexpr std::int8_t UNKNOWN = -1, FREE = 0, OCCUPIED = 100;
    GridMap(int width, int height, double resolution);
    int width() const;  int height() const;  double resolution() const;
    std::int8_t get(int x, int y) const;                  // 越界：debug assert，release 返回 UNKNOWN
    void set(int x, int y, std::int8_t value);            // 越界：debug assert，release 忽略
    std::vector<std::int8_t>& data();                     // 行主序 y*width+x
    const std::vector<std::int8_t>& data() const;
    int count(std::int8_t value) const;
    bool save(const std::filesystem::path& yaml, std::string* error = nullptr) const;
    static bool load(const std::filesystem::path& yaml, GridMap& out,
                     std::string* error = nullptr);
};
```

- 内部值：`-1` / `0..100`。
- **越界和 `send_vel_cmd` 用同一套策略**：debug 下 `assert`（对标 Python 版抛 `IndexError` / `ValueError`），release 下不崩——`get` 返回 `UNKNOWN`，`set` 忽略这次写入，值域超出 `-1..100` 时 clamp。理由：本库不用异常，但也不能让一个下标错误把进程带走。
- `save()` 写 YAML **固定模板** + 同名 `.pgm`，并按 trinary 阈值把中间值压成三值（唯一交付动作）。
- PGM 自己实现：P5、`P5\n<w> <h>\n255\n`、行序上下翻转、`-1→205 / 0→254 / 100→0`；读回只产出三值。
- YAML 写死模板（`image / resolution / origin / negate / occupied_thresh / free_thresh / mode`），读的时候用逐行扫描，只认这 7 个键，`origin` 跳过不解释。

#### `MapView` — `mapView.h` / `source/src/mapView.cpp`（仅 `BUILD_VIEW`）

```cpp
class MapView {
public:
    static std::unique_ptr<MapView> create(std::string title = "地图",
                                           std::string* error = nullptr);
    ~MapView();
    void update(const GridMap& grid);   // 拷贝 + 通知，立刻返回，不碰 GL
    bool is_open() const;
    void close();
private:
    struct Impl;  std::unique_ptr<Impl> impl;
};
```

### 4.2 私有（`source/inc/`）

| 类 | 文件 | 职责 |
|---|---|---|
| `CarObject` | `carObject.h/.cpp` | pimpl 实体：连接、订阅/广告、收帧分发、三个邮箱、`PendingCalls`、tf 请求组装与回包翻译；`on_message()` 跑在 ② |
| `Mailbox<T>` | `mailbox.h` | 最新帧槽：`put / take / peek / clear / count / last_at` |
| `PendingCalls` | `pendingCalls.h/.cpp` | 服务请求登记与唤醒：`wait(id, timeout)` / `fulfill(id, values)` / `clear()`。表项是 `shared_ptr`，等待方超时后自己摘掉；查不到 `id` 的迟到回包直接丢弃 |
| `ErrorSink` | `errorSink.h` | `mutex` + `string`，`Car` 和 `CarObject` 共享一份；`last_error()` 从这儿读 |
| `WsClient` | `wsClient.h/.cpp` | IXWebSocket 薄封装：`open / close / is_open / send_text / set_on_message` |
| `detail::protocol` | `protocol.h/.cpp` | 自由函数：`sanitize` / `make_*` / `parse_*` / `wire_name(FrameId)` |
| `detail::mapio` | `mapIo.h/.cpp` | `write_pgm / read_pgm / write_yaml / read_yaml` |

### 4.3 测试专用
`MockRosbridge`（`test/mockRosbridge.h/.cpp`）：用 `IXWebSocketServer` 起假 rosbridge，回放固定帧，含 tf 成功/失败两种回包。

### 4.4 与 Python 版的对应

| Python | C++ |
|---|---|
| `RobotClient` | `Car` |
| `_tf.TransformQuery` | `PendingCalls` + `Car::get_transform` |
| `messages.py` | `detail::protocol` |
| `types.py` | `basicType.h` + `frameType.h` |
| `exceptions.py` | `ResponseCode` + `last_error()` |
| `Topics` | `CarOptions::topics` |
| `roslibpy.Ros/Topic/Service` | `WsClient` + `Mailbox` + `PendingCalls` |
| `rosmaster_gridmap.core` | `GridMap` |
| `rosmaster_gridmap.pgm` + `yamlio` | `detail::mapio` |
| `rosmaster_gridmap.view` | `MapView` |
| `tools/mock_rosbridge.py` | `MockRosbridge` |
| `diagnose_text()` | `Car::diagnose_text()` |

唯一故意不照抄：Python 的模块级单例（`init()` / `get_client()`）。C++ 里那是全局对象，静态初始化顺序与线程都不好处理；一个 `Car` 局部变量等价。

---

## 5. 目录结构

```
cpp_client/
├── CMakeLists.txt                  project(rosmaster) · C++17　← 现名 CMakelists.txt，要改
│                                   options: BUILD_TEST / BUILD_EXAMPLE / BUILD_VIEW
├── include/rosmaster/
│   ├── car.h                       Car · CarOptions · Topics
│   ├── basicType.h                 Vector3 · Quat · Transform · FrameId · ResponseCode
│   ├── frameType.h                 OdomPose · ImuFrame · LaserFrame
│   ├── gridMap.h
│   └── mapView.h                   BUILD_VIEW
├── source/
│   ├── inc/   carObject.h  errorSink.h  mailbox.h  pendingCalls.h  wsClient.h  protocol.h  mapIo.h
│   └── src/   car.cpp  basicType.cpp  carObject.cpp  pendingCalls.cpp
│              wsClient.cpp  protocol.cpp  mapIo.cpp  gridMap.cpp  mapView.cpp
├── example/   minimal_demo.cpp  mapview_demo.cpp
├── test/      CMakeLists.txt  check.h  map_tool.cpp  cross_check.py  mockRosbridge.h/.cpp
│              test_basicType.cpp  test_protocol.cpp  test_car_connect.cpp   ← ctest
│              test_gridMap.cpp                                            ← ctest（含真值图）
│              test_live.cpp  test_stress.cpp  test_view.cpp               ← 手动（真车 / 开窗）
└── docs/      ROSBRIDGE_PROTOCOL.md  architecture.svg  PLAN.md
```

> 现有文件名是 `CMakelists.txt`（小写 `l`）。Windows 的 NTFS 不分大小写所以一直能配置，**Linux 上 CMake 只认 `CMakeLists.txt`**，会直接报「目录里没有 CMakeLists.txt」。阶段 0 第一步一起改掉。

---

## 6. 依赖与构建

| 依赖 | 版本 | 用途 | 交付方式 |
|---|---|---|---|
| CMake | ≥ 3.20 | 构建 | 现改（原为 4.0） |
| C++ | 17 | `std::filesystem`（含 `u8path`）/ `std::thread` / 结构化绑定 | 现改 |
| IXWebSocket | v13.0.0 | WebSocket 客户端 + 测试用服务端 | FetchContent（现有） |
| nlohmann_json | v3.12.0 | JSON | FetchContent（现有） |
| GLFW | 3.4 | 窗口与输入（仅 `BUILD_VIEW`） | FetchContent（新增） |
| Dear ImGui | v1.91.8 | 显示（仅 `BUILD_VIEW`） | FetchContent（新增） |
| OpenGL | 系统 | `rosmaster_view` 里的纹理上传 | `find_package(OpenGL)`（Windows 即 opengl32） |

- `BUILD_VIEW` 默认 **ON**。GLFW / ImGui 走 FetchContent，**configure 阶段需要能访问 GitHub**；拉不到就是 configure 失败。
- 没有网络、或不想编显示模块：`-DBUILD_VIEW=OFF`。**不存在「检测不到就自动跳过」**——CMake 没有能接住 `FetchContent` 失败的语法，那条承诺做不到。
- `BUILD_TEST` / `BUILD_EXAMPLE` 默认 OFF（沿用现有）。
- 显示模块一行都不进核心库的依赖图。
- MSVC 需开 `/utf-8`；路径统一走 `std::filesystem::u8path`（工作目录含中文）。

---

## 7. 分阶段计划

每阶段独立可验；**上一阶段验收通过再进下一阶段**。

### 阶段 0 · 骨架能跑（最小闭环）
范围：`Car` + `CarObject` + `WsClient` + `protocol` 的 connect/publish 部分；修掉现有骨架的编译错误。
验收：
1. `minimal_demo` 连上 `192.168.143.129:9090`，先取到一帧基线位姿（`get_odom_pose` 返回 `Success`），发一帧 `0.2`，1 秒后再取位姿，位移 > 0。
2. 连不存在的地址返回 `false`，`last_error()` 非空且说得清。
3. `BUILD_TEST=ON` 时全部测试通过。

> **阶段 0 完成记录（2026-11-30）**
> - 三路 `parse_*` 和 `Mailbox` **提前做进了阶段 0**：否则 `diagnose_text()` 会显示「/scan：0 帧」，是假信息。阶段 1 因此只剩验收项要跑，没有代码要做。
> - `get_transform()` 现在是明确的占位：返回 `LossConnection`，`last_error()` 写「尚未实现（计划阶段 2）」。
> - 实测（`192.168.143.129`）：`/scan` 6.7 Hz、`/imu/data` 9.6 Hz、`/odom` 9.4 Hz；发一帧 `0.2` 后位移 **0.0992 m**。
> - 构建工具链：CMake 4.4.4 + Ninja + MSYS2 `ucrt64` g++ 15.1.0。CMake 默认会选 NMake，而本机没有 `nmake`，所以必须显式给 `-G Ninja -DCMAKE_CXX_COMPILER=.../g++.exe`。

### 阶段 1 · 三路数据 + 邮箱 + 诊断
范围：`Mailbox` + 三个 `parse_*` + `diagnose_text()`。
验收：
1. 与 Python 客户端同时测，`/scan` ≈6.65 Hz、`/imu/data` ≈9.26 Hz、`/odom` ≈9.09 Hz，误差 ≤10%。
2. `get_laser_frame` 连续两次调用，第二次返回 `Empty`；`get_odom_pose` 连续两次返回同一帧。
3. IMU 冒烟：确认 `/imu/data` 有帧（若仍为 0 帧，先查仿真器启动时序，不阻塞其它两条）。
4. `diagnose_text()` 输出四段（`/scan`、`/imu/data`、`/odom`、`/cmd_vel`），每段含帧数、实测 Hz、最近一帧距今多少秒；字段与 Python 版一致，方便两边对照。

> **阶段 1 完成记录（2026-11-30）** —— 代码在阶段 0 就一起做完了，这里只跑验收。
> 现场实测（`test_live`，`192.168.143.129`）：`/scan` 6.7 Hz、`/imu/data` 9.1–9.6 Hz、`/odom` 8.6–9.1 Hz；odom 连读两次同一帧；`get_laser_frame` 第二次返回 `Empty`、`peek_laser_frame` 仍能拿到那一帧；IMU 有帧。
> **顺手修掉一个真 bug**：`Mailbox` 原来只有一个槽，`take()` 清空后 `peek()` 就看不到东西了。现在按 Python 的 pending/last 两份实现。

### 阶段 2 · 坐标变换
范围：`PendingCalls` + `call_service` + 失败路径翻译。
验收：
1. `get_transform(BaseLink, LaserLink)` 返回 `(0.043, 0, 0.11)` + 180° 偏航（容差 `1e-6`）。
2. `values.success=false` 的解析用 `test_protocol` 夹具覆盖（§2.2 的真实回包）。**公开 API 上不做这条验收**：`FrameId` 只有 5 个值，正好等于服务端的 `Allowed frames`，构造不出非法帧名。
3. 服务不存在 / 断开连接 → 2 秒内返回失败，不泄漏、不崩溃。
4. 三个 `test_protocol` 夹具直接使用第 2.2、2.3 节的真实回包。
5. 线程安全压测：`MockRosbridge` 下开 4 个线程并发跑 `send_vel_cmd` / `get_laser_frame` / `get_transform` 共 2 秒，不崩、不死锁、不出现 use-after-free（Release + Debug 各跑一次）。

> **阶段 2 完成记录（2026-11-30）**
> 现场实测（`test_live` / `test_stress`，`192.168.143.129`）：
> - `get_transform(BaseLink, LaserLink)` → `t=(0.043, 0, 0.11)`、`q=(0, 0, 1, 6.12323e-17)`，与 §2.2 一致；
> - `odom ← base_link` 的 `z = 0.0714`，说明服务端确实做了链条合成；
> - 4 线程并发 2 秒：scan 取到 13 / 空 113、odom 127、cmd 126、tf 成功 61 / 失败 0、断线 0，无崩溃无死锁。
>
> **偏离计划一处**：压测**没走 `MockRosbridge`**，而是直接连真车（只发零速）。`MockRosbridge`（`IXWebSocketServer`）还没写，它是"CI 不依赖真车"的前提，留给阶段 3 或单独一轮补上。

### 阶段 3 · 栅格地图
范围：`GridMap` + `mapIo`。
验收：
1. `save()` 产出的 YAML 与 `python_client/拍图输出/*.yaml` 同格式（10 行、块式 `origin`）。
2. **跨语言往返**：C++ 存 → Python `GridMap.load()` 读出值一致；Python 存 → C++ `load()` 读出值一致（用 `maze_3_6x6.yaml` 与手工构造的图各测一次）。跑 Python 那一侧的解释器需要装 `PyYAML`。
3. 中间值（如 `37`）存盘后读回为 `-1`。
4. P5 头、行序、`-1/0/100 → 205/254/0` 逐字节对齐。

> **阶段 3 完成记录（2026-11-30）**
> - `GridMap` + `mapIo` 落地；`save()` 是唯一把中间值压成三值的出口，`load()` 只产出 `-1 / 0 / 100`。
> - PGM 读支持 `#` 注释、CRLF 头、`maxval` 1..65535（含 16 位采样重标定）。
> - `test_gridMap`（ctest，无需真车）：容器语义、YAML 逐字节等于模板、PGM 头/行序/像素、中间值压平、
>   读真实产物（`matched_map` 与 `maze_3_6x6` 都是 122×123）、错误路径、CRLF+65535 头。
> - `test/map_tool.cpp` + `test/cross_check.py`：与 Python `rosmaster_gridmap` **双向对拍**，
>   YAML 文本与 **PGM 字节完全相同**。跑法：
>   ```
>   D:\miniforge\envs\bigwork\python.exe test\cross_check.py ^
>       build\test\map_tool.exe build\testdata\cross
>   ```
>   （机器上只有 `anime` / `bigwork` / `test_proj` 三个环境装了 PyYAML。）
> - **踩到的坑**：Windows 的 `argv` 是本机 ANSI 编码，而 MinGW 的 `std::filesystem`
>   把窄字符串按 UTF-8 解释；中文目录一转换就抛 `Illegal byte sequence`。
>   `map_tool` 里先用 `MultiByteToWideChar` 转宽字符再构造 `path`。库本身不受影响——
>   它收的是调用方已经构造好的 `std::filesystem::path`。
>
> **真实案例补充（`test/map/`）**
> - 那份 `maze_3_6x6.yaml` 不是 map_saver 风格：键序不同、`origin` 是流式 `[-2.58, -3.58, 0]`、
>   `free_thresh: 0.25`。解析器都能吃（`origin` 跳过不解释），但 **`free_thresh=0.25` 会把
>   345 个灰色「未知」格子读成空闲**——这正是《进阶指南》4.3 说的坑。
> - 因此 `GridMap::load()` 加了 `warning` 出参，对标 Python 版的 `RuntimeWarning`；
>   断言：122×123、0.05、`FREE 13464 / OCCUPIED 1542 / UNKNOWN 0`，与 Python 逐格一致。
> - 同目录的 `maze.png`（461×461，白/黑/灰 + 黄色轨迹）是**结构参照，不是逐格 oracle**：
>   按格心采样最好也只有 96.4%，整格多数投票 94.9%。C++ 与 Python 的逐格一致性才是硬指标。

### 阶段 4 · 显示窗口
范围：`MapView` + ImGui/GLFW。
验收：
1. `create()` 返回时窗口已出现在桌面。
2. 用户主循环 `sleep(3s)` 期间窗口仍可拖动缩放，不出现「未响应」。
3. 点 × 后 `is_open()` 变 `false`，析构 join 线程，无泄漏。
4. `BUILD_VIEW=OFF` 时核心库不引入任何 GL/ImGui 依赖。

> **阶段 4 完成记录（2026-11-30）**
> - `mapView.h/.cpp` 落地，编成独立的 `rosmaster_view` 静态库；核心库 `rosmaster` 的依赖图里没有 GL / GLFW / ImGui。
> - 渲染线程独占窗口、GL 上下文、ImGui 上下文；`create()` 同步等就绪（15 秒超时），`update()` 拷贝 + 通知后立即返回。
> - 中文界面：优先 `C:/Windows/Fonts/msyh.ttc`（`.ttc` 用 `FontNo=0`），失败退 `simhei` / `simsun`，最后退默认字体（只剩 ASCII）。
> - `test_view` 全过：`create()` 同步返回、主线程卡 3 秒窗口仍存活、1000×1000 大图不崩、`close()` 幂等、关闭后 `update()` 不崩。
> - `-DBUILD_VIEW=OFF` 验证：构建图里完全没有 `imgui` / `glfw` / `opengl` 目标。
> - **踩到的坑**：
>   - ImGui 1.91.8 的 `ImTextureID` 是整数（`ImU64`）而不是 `void*`；`ImMin` 已被移除（用 `std::min`）。
>   - `GL_CLAMP_TO_EDGE` 是 GL 1.2 常量，只带 `glfw3.h` 时没有定义（去掉了 wrap 设置，UV 本来就是 0..1）。
>   - 必须显式链 `OpenGL::GL`，否则静态库里对 `glBindTexture` 等的引用在链接期找不到。
>   - GLFW 的 clone 被网络打断过，CMake 自己重试 3 次后失败；网络恢复后重配即通过。
>
> **后补：可选的标记点（2026-11-30）**
> `MapView::update(grid, MapMarker)` 会在地图上画一个红点，用来标小车位置。
> 坐标是**栅格坐标**（列/行，可带小数），因为 `GridMap` 故意不保存 `origin`，
> 窗口没法做世界坐标换算——调用方本来就有那套 `world -> cell` 换算。

### 阶段 5 · 端到端（原计划外，2026-11-30 补做）

`test/test_mapping.cpp` 把四个模块串起来：连车 → `get_transform` 拿雷达安装位姿 →
逐束激光在 odom 里画射线（途中空闲、末端占据）→ `GridMap` → `MapView` 实时显示 → 存盘。

实测（`192.168.143.129`，各 20 秒）：

| 模式 | 帧数 | 位移 | 占据 | 空闲 |
|---|---|---|---|---|
| 原地扫 | 133 | 0 | 359 | 2441 |
| `--move` 自主避障 | 134 | 2.62 m | 1217 | 4942 |

产物：`build/testdata/out/live_map.yaml` + `.pgm`（160×160 @0.05，origin −4, −4），
转成 PNG 后能看出完整的走廊、拐角和墙。

### 阶段 6 · 开环建图实验（2026-11-30）

`test/test_map_openloop.cpp`：**只用公开 API**（`Car` / `GridMap` / `MapView`）建图，
运动纯开环——按固定速度定时发，不看任何传感器反馈。
场景每轮重置地图，跑完拿 `test/map` 的真值图打分（真值图只在**打分**时出现）。

重启仿真、从出生点开始的一轮：

| 场景 | 位移 | 准确率 | 误报 |
|---|---|---|---|
| `static`（原地不动，对照组） | 0 | **100%** | 0 |
| `straight`（0.15 m/s × 4 s） | 0.558 m | **100%** | 0 |
| `turn`（0.5 rad/s 原地转） | 0 | **79.6%** | 160 |
| `slowturn`（0.1 rad/s 转同样的角度） | 0 | **99.8%** | 1 |
| `square` | 0.079 m | 80.1% | 211 |
| `patrol` | 0.419 m | 89.3% | 95 |

用 `test/drift_probe.py`（走 `/ground_truth/odom`，用户拿不到）量了一次「命令 90°」：

```
命令 90°  →  odom +85.60°  /  真值 +85.67°  →  偏航误差 −0.07°
```

**结论（推翻了最初"odom 漂了"的猜测）**：

1. **里程计很准**：一次 90° 原地转，odom 与真值差 0.07°。
2. 机器人**转不满**：命中 90° 的命令只转了 85.7°，这是速度起停斜坡，属于控制标定问题，不是建图问题。
3. `turn` 掉到 79.6% 的真凶是**扫描拖影**：一帧 `LaserScan` 跨 0.134 s，0.5 rad/s 时首末束相差 3.8°，
   而整帧只用一个位姿去投影。把转速降到 0.1 rad/s（拖影 0.8°）后准确率回到 99.8%。
4. 所以真要做建图，要么转弯时降速，要么按 `time_increment` / IMU 做去畸变——
   这台仿真器的 `time_increment` 恒为 0，只能靠外部补偿。

**去畸变实验（`--deskew`，只加在测试里，不进库）**

做法：一帧雷达跨 `scan_time`，最后一束最"新"，第 i 束早 `(N-1-i)/N × scan_time` 秒；
期间车按 `OdomPose::angular_velocity.z` 转过一个角，于是把该束的点反向转回去再投到 odom 里。

| 场景 | 不去畸变 | 去畸变 |
|---|---|---|
| `turn`（0.5 rad/s） | 79.6% | **92.6%**（误报 160 → 44） |
| `square`（含撞墙） | 80.1% | **63.1%** |

结论有两条：

- 纯旋转时去畸变明显有效，说明"拖影"这个归因是对的。
- 但 `square` 反而变差：那个场景里车会卡在墙上，**轮子打滑时 odom 的角速度是假的**，
  拿它去纠正反而把点转歪。也就是说去畸变的输入（角速度）本身需要可信 —— 更稳的做法是用 IMU
  的陀螺仪读数（不受轮子打滑影响），或者干脆只在"没有碰撞、匀速转"的时候用。
- 注意 `square` 的两次运行起点姿态和轨迹都不同，这组对比不是严格的 A/B，只能当方向性证据。

---

## 8. 测试策略
- **纯函数优先**：`protocol`、`mapIo`、`quat` 全部是不碰网络的纯函数，夹具直接贴真实回包。
- **回环测试**：`MockRosbridge`（IXWebSocketServer）在同一进程起假 rosbridge，`Car` 连它跑完整链路，CI 不需要真车、不需要 Python。
- **跨语言对标**：地图文件用 Python 版当 oracle（阶段 3 验收第 2 条）。
- **真机回归**：每个阶段末跑一次 `192.168.143.129`。

---

## 9. 风险与已知坑

| 风险 | 处理 |
|---|---|
| `Infinity` / `NaN` 不是合法 JSON，nlohmann 会抛 | 入站文本统一过 `sanitize()`：字符串外 `Infinity→1e308`、`-Infinity→-1e308`、`NaN→null`；读出时 `>=1e308` 还原为 `+inf`，`null` → `NaN`。实测两台实例都没出现，属防御性 |
| `/lookup_transform` 的 `result` 与 `values.success` 不等价 | 只认 `values.success`，见 2.2 |
| 服务不存在时 `values` 是字符串 | 解析层同时吃对象与字符串两种形态 |
| 四元数 `w=6.12e-17` | 不做等值比较，用容差 |
| 中文路径 | `/utf-8` + `u8path`；实在出问题把工程挪到短路径 |
| 用 **CMake 4** 构建时，上游 IXWebSocket 的老 `cmake_minimum_required` 会被拒 | 加 `-DCMAKE_POLICY_VERSION_MINIMUM=3.5`。本工程自身只要求 3.20，用 3.x 构建就不会遇到 |
| 远端 0.5 秒看门狗 | 库不自动重发；连续运动是调用方按 ~10 Hz 循环 |
| `get_transform` 阻塞 2 秒 | 不进高频循环；显示线程独立，窗口不受影响 |
| 断线时正在等的 `get_transform` 白等满 2 秒 | 接受。不唤醒换来没有锁竞态，见 §3 |
| 多线程调用 `Car` | 已做成线程安全（§3.1）；但 `get_transform` 依然阻塞**调用它的那个线程** |
| `BUILD_VIEW` 需要联网 | configure 阶段拉 GLFW/ImGui；没网就 `-DBUILD_VIEW=OFF` |
| `FrameId` 枚举写死了 5 个帧名 | 换部署（帧名不同）要改库重编。本版不处理；真需要时加 `CarOptions::FrameNames` 映射表，用户仍只见枚举 |
| 渲染线程持有 GL 上下文 | 所有 GL/ImGui 调用只在 ③；`update()` 绝不碰 GL |
| **`ix::initNetSystem()` 必须自己调** | IXWebSocket 在 Windows 上不会替你 `WSAStartup`（见它的 `docs/usage.md`）。不调的话所有连接都失败，而且 `errMsg` 是**空串**，报错信息毫无线索。本库在 `WsClient` 构造时用函数内静态量调一次，**不** `uninitNetSystem()`（多连接/多 Car 时会互相踩） |
| macOS 窗口必须主线程 | 明确不支持；平台边界写进 README |

---

## 10. 本版替你做的决定（不同意就划掉）

原来的「待定」项全部拍板，避免实现时反复拉扯：

1. **`ImuFrame` 补 `orientation`（`Quat`）**。三个 9 元协方差**不补**：27 个 `double`/帧，本工程用不到，真要的时候从原始 JSON 取。
2. **`OdomPose` 不补** `quaternion` 和 `child_frame_id`。`yaw` 已经由四元数算好；父/子帧由 `FrameId` 枚举表达。
3. **不提供 `last_error_code()`**。服务端 `error_code` 只写在 `last_error()` 文本里，排查够用。
4. **改名**：`client.h` → `car.h`，`Controller` → `Car`。阶段 0 第一步做。
5. **删掉 `cmake-build-debug/` 后重配**：里面是旧 project 名和旧 CMake 缓存。

---

## 11. 使用者看到的样子

```cpp
#include <rosmaster/car.h>
#include <chrono>
#include <thread>

int main() {
    rosmaster::Car car;
    if (!car.try_connect("192.168.143.129")) {          // 端口默认 9090
        std::cerr << car.last_error() << "\n";
        return 1;
    }

    rosmaster::OdomPose before{}, after{};
    if (car.get_odom_pose(before) != rosmaster::ResponseCode::Success) {
        std::cerr << "还没收到 /odom：" << car.last_error() << "\n";
        return 1;                                       // 刚连上时可能发生，等一会儿再试
    }

    car.send_vel_cmd(0.2);                               // 一帧，车走约 0.5 秒
    std::this_thread::sleep_for(std::chrono::seconds(1));

    if (car.get_odom_pose(after) != rosmaster::ResponseCode::Success) {
        std::cerr << car.last_error() << "\n";
        return 1;
    }
    std::cout << "走了 " << (after.position - before.position).norm() << " m\n";
}
```

带窗口建图（接上面那段，`car` 已连上；`running` 是自己的退出条件）：

```cpp
rosmaster::GridMap grid(122, 123, 0.05);
auto view = rosmaster::MapView::create("建图");        // 窗口立刻出现
while (running) {
    rosmaster::LaserFrame scan;
    if (car.get_laser_frame(scan) == rosmaster::ResponseCode::Success) {
        // 坐标换算、画格子：全是调用方自己的代码
    }
    view->update(grid);                                  // 拷贝完立刻返回
}
grid.save("map.yaml");                                   // 同时写 map.pgm
```

查变换：

```cpp
rosmaster::Transform tf;
if (car.get_transform(rosmaster::FrameId::BaseLink,
                      rosmaster::FrameId::LaserLink, tf) != rosmaster::ResponseCode::Success) {
    std::cerr << car.last_error() << "\n";
}
```

窗口内容：标题栏 + 一张等比缩放的栅格图（黑=占据、白=空闲、灰=未知），无按钮、无菜单、无坐标轴。

---

## 12. 备注

- 已核对：`python_client` 全库**没有任何地方**订阅 `/tf`；tf 只走 `/lookup_transform` 服务（[client.py](../../python_client/rosmaster-client-0.3.0-src/rosmaster-client-0.3.0/src/rosmaster_client/client.py) 222–229 行只订阅 scan/odom/imu 并 advertise cmd_vel）。
- 临时探针脚本（8 个）在 `%TEMP%\dsh-probe-rosbridge\`，可随时删除，不属于工程。
