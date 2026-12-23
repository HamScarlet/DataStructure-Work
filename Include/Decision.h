#ifndef __DECISION_H
#define __DECISION_H

#include "Map_model.h"
#include "RobotTuning.h"
#include "Sensor.h"
#include <array>
#include <unordered_map>
#include <vector>

typedef enum{
    //决策
    TURN_LEFT,
    TURN_RIGHT,
    BACKWARD,
    FORWARD,
    STOP,

    //情况
    BLOCKED,    
    GOAL_REACHED,
    LEFT_CLEAR,
    RIGHT_CLEAR,

    //占位
    NO_MEAN
}TREE_ITEM;

// 雷达全周按角度分桶，扇区数组记录最近距离和是否有可用数据。
struct ObstacleClearance {
    double front = 0.0;
    double left = 0.0;
    double right = 0.0;
    double rear = 0.0;
    std::array<double, ROBOT_SCAN_SECTOR_COUNT> sector_clearance{};
    std::array<bool, ROBOT_SCAN_SECTOR_COUNT> sector_seen{};
    bool front_seen = false;
    bool left_seen = false;
    bool right_seen = false;
    bool rear_seen = false;
};

struct VelocityCommand {
    double vx = 0.0;
    double vy = 0.0;
    double wz = 0.0;
};

// 决策二叉树的层序表，NO_MEAN 保留空位以维持父子下标关系。
TREE_ITEM const Condition_table[] = {               BLOCKED,
                                        FORWARD,           GOAL_REACHED,
                                    NO_MEAN,    NO_MEAN, LEFT_CLEAR,        STOP,
    NO_MEAN,NO_MEAN,NO_MEAN,NO_MEAN,        RIGHT_CLEAR,    TURN_LEFT,  NO_MEAN,NO_MEAN,
NO_MEAN,NO_MEAN,NO_MEAN,NO_MEAN,NO_MEAN,NO_MEAN,NO_MEAN,NO_MEAN,BACKWARD,TURN_RIGHT};

#define TABLE_LEN       25

class Decision_tree{
    typedef struct node{
        TREE_ITEM info;
        struct node *false_child,*true_child;//左：假；右：真
    }bitree;

    public:

    bitree *root;

    Decision_tree(void);
    TREE_ITEM Make_decision(void);
    TREE_ITEM Make_decision(bool blocked, bool goal_reached,
                            bool left_clear, bool right_clear) const;
    TREE_ITEM Make_decision(const Environmental_map& map,
                            int robot_x, int robot_y,
                            double odom_x, double odom_y, double yaw_rad,
                            const ObstacleClearance& clearance,
                            bool fresh_scan,
                            double resolution = ROBOT_MAP_RESOLUTION_M,
                            double reverse_distance = ROBOT_ESCAPE_REVERSE_DISTANCE_M);
    ObstacleClearance Measure_clearance(const std::vector<RADAR>& points) const;
    VelocityCommand Command_for(TREE_ITEM action) const;
    void show_tree(void);
    TREE_ITEM Check_condition(bitree *condition);

private:
    // 联机控制在多个周期之间保存状态，用有限状态机执行避障和脱困。
    enum class EscapePhase {
        Normal,
        Reverse,
        Turn,
        Hold
    };

    RoundQueue recent_front_clearance_;
    EscapePhase escape_phase_ = EscapePhase::Normal;
    double reverse_start_x_ = 0.0;
    double reverse_start_y_ = 0.0;
    double reverse_start_yaw_ = 0.0;
    double last_turn_yaw_ = 0.0;
    double accumulated_turn_ = 0.0;
    double turn_target_angle_rad_ = 0.0;
    double turn_max_angle_rad_ = 0.0;
    int turn_direction_ = 1;
    bool turn_is_escape_ = false;
    int reverse_ticks_ = 0;
    int turn_ticks_ = 0;
    int blocked_cycles_ = 0;
    bool prefer_left_ = true;
    bool have_last_region_ = false;
    int last_region_key_ = -1;
    std::unordered_map<int, int> region_visits_;  // 用哈希表记录区域编号到进入次数的映射。
};

// 二维 KD 树原型：已实现点云插入，近邻查询和障碍聚类为预留功能。
class KD_Tree{
    typedef struct tree_node{
        RADAR data;
        struct tree_node *lchild,*rchild;
    }node;

    typedef struct data_node{
        RADAR data;
        struct data_node *next;
    }Link;

    typedef struct {
        RADAR center;
        int num;
        Link *head;
    }Object;

    node *root;

    public:
    KD_Tree();
    void Add_data(RADAR);
};

#endif
