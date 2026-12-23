#pragma once

// 小车参数集中配置。距离单位为米，时间单位为秒，角度参数统一使用度。
// 修改后重新编译生效；转向速度仍使用 rad/s，以匹配底盘速度接口。

// 地图参数：尺寸和分辨率决定局部地图覆盖范围及栅格精度。
#define ROBOT_MAP_SIZE_CELLS                  300    // 地图边长（格）；覆盖边长为格数乘以分辨率
#define ROBOT_MAP_RESOLUTION_M                0.05   // 每个地图格的实际长度
#define ROBOT_MAP_REGION_SIZE_M               0.25   // 访问记录区域大小；越大越不容易重复走同一小片区域
#define ROBOT_MAP_ROUTE_HALF_WIDTH_M          0.10   // 评估候选路线时检查中心线两侧的半宽
#define ROBOT_MAP_ROUTE_LOOKAHEAD_M           1.00   // 评估转向路线的前视距离
#define ROBOT_MAP_ROUTE_STEP_M                0.10   // 沿候选路线逐段检查的间隔
#define ROBOT_MAP_VISIT_PENALTY               0.22   // 已走过区域的评分扣分；增大可减少原地兜圈
#define ROBOT_MAP_UNKNOWN_SCORE               0.10   // 未知地图格的路线评分
#define ROBOT_MAP_FREE_SCORE                  0.18   // 已知空闲地图格的路线评分
#define ROBOT_MAP_CLEARANCE_SCORE_CAP_M        10.0   // 计入评分的雷达净空距离上限
#define ROBOT_MAP_CLEARANCE_SCORE_WEIGHT       0.45   // 雷达净空距离对路线评分的权重
#define ROBOT_MAP_OCCUPIED_STEP_PENALTY        0.30   // 候选路线上遇到障碍时每步的评分扣分
#define ROBOT_MAP_TURN_SCORE_TIE_MARGIN        0.35   // 左右路线评分差小于此值时视为接近，交替选择

// 控制与通信参数：传感器数据过期时控制器会停车。
#define ROBOT_CONTROL_PERIOD_MS                100    // 主控制循环周期；100 ms 约为 10 Hz
#define ROBOT_STATUS_LOG_INTERVAL_S            1.0    // 控制台状态日志的最短输出间隔
#define ROBOT_MAX_SENSOR_AGE_S                 0.50   // 里程计或雷达数据最大允许年龄
#define ROBOT_INITIAL_DATA_WAIT_MS              50    // 启动时等待首帧数据的单次间隔
#define ROBOT_INITIAL_DATA_WAIT_ATTEMPTS        40    // 启动时等待首帧数据的最多次数

// 避障距离参数：停车阈值应结合车体尺寸、制动距离和雷达安装位置调整。
#define ROBOT_FRONT_STOP_DISTANCE_M            0.6   // 前方近障碍停车阈值；调小可减少过早停车
#define ROBOT_FRONT_OPEN_DISTANCE_M            1  // 脱困转向后认为前方已打开的距离
#define ROBOT_SIDE_CLEAR_DISTANCE_M            0.3   // Hold 恢复判断的侧向净空；局部窄道可适当降低
#define ROBOT_TURN_CLEARANCE_MIN_M              0.6   // 候选方向扇区要求的最小雷达净空
#define ROBOT_REAR_CLEARANCE_MARGIN_M           0.10   // 倒车距离外额外保留的后方安全余量

// 死路倒车与脱困参数：地图和雷达都确认安全后才会执行倒车。
#define ROBOT_ESCAPE_REVERSE_DISTANCE_M         0.6   // 死路脱困时计划倒车距离
#define ROBOT_ESCAPE_CORRIDOR_HALF_WIDTH_M      0.15   // 地图检查倒车通道时的半宽
#define ROBOT_ESCAPE_MIN_REVERSE_PROGRESS_M     0.15   // 倒车进展不足此距离时放弃转向并停车
#define ROBOT_ESCAPE_MIN_REMAINING_M            0.10   // 倒车剩余距离的最小检查长度
#define ROBOT_FRONT_FILTER_SAMPLES              3      // 前方距离采用最近若干次扫描的保守最小值
#define ROBOT_DEAD_END_CONFIRM_SCANS            4      // 连续确认死路的扫描次数，避免单帧误判
#define ROBOT_REVERSE_TIMEOUT_TICKS             80     // 倒车最长控制周期数，超时停车
#define ROBOT_TURN_TIMEOUT_TICKS                100    // 转向最长控制周期数，超时停车

// 转向角参数均为度：普通避障小角度修正，死路倒车后才执行大角度转向。
#define ROBOT_AVOID_TURN_ANGLE_DEG              15.0   // 普通避障枚举候选方向的起始角，从较小偏转开始评估
#define ROBOT_AVOID_TURN_INCREMENT_DEG          10.0   // 小角度修正后仍受阻时，每次追加的角度
#define ROBOT_AVOID_TURN_MAX_ANGLE_DEG          60.0   // 普通避障允许的最大累计转角
#define ROBOT_AVOID_CANDIDATE_STEP_DEG          10.0   // 路线评分时候选转角的间隔
#define ROBOT_ESCAPE_TURN_ANGLE_DEG             90.0   // 倒车脱困后的目标转向角
#define ROBOT_ESCAPE_MAX_TURN_ANGLE_DEG         180.0  // 脱困转向绝对上限，达到仍未打开则停车

// 雷达角度分区参数均为度，按车体坐标系定义：左正右负。
#define ROBOT_SCAN_SECTOR_COUNT                 72     // 360° 分为 72 个方向扇区，每个 5°
#define ROBOT_SCAN_CANDIDATE_HALF_WIDTH_DEG     10.0   // 评估某候选行进方向时纳入其两侧扫描角范围
#define ROBOT_SCAN_FRONT_HALF_ANGLE_DEG         26.0   // 前方扇区半角
#define ROBOT_SCAN_SIDE_MIN_ANGLE_DEG           32.0   // 左右侧扇区起始角
#define ROBOT_SCAN_SIDE_MAX_ANGLE_DEG           97.0   // 左右侧扇区结束角
#define ROBOT_SCAN_REAR_MIN_ANGLE_DEG           155.0  // 后方扇区起始角（绝对角度）
#define ROBOT_SIDE_EXIT_ANGLE_DEG               90.0   // 地图路线评分使用的侧向候选方向
#define ROBOT_PI                                3.14159265358979323846
#define ROBOT_DEG_TO_RAD(degrees)               ((degrees) * ROBOT_PI / 180.0)

// 底盘速度参数：线速度为 m/s，角速度接口单位为 rad/s。
#define ROBOT_FORWARD_SPEED_MPS                 0.2   // 前进速度
#define ROBOT_REVERSE_SPEED_MPS                -0.1   // 倒车速度（负值表示后退）
#define ROBOT_TURN_SPEED_RADPS                  1   // 原地转向角速度
