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

struct ObstacleClearance {
    double front = 0.0;
    double left = 0.0;
    double right = 0.0;
    double rear = 0.0;
    std::array<double, 8> sector_clearance{};
    std::array<bool, 8> sector_seen{};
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
    std::unordered_map<int, int> region_visits_;
};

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
    //设置阈值，最小距离大于阈值则判定为新的障碍物
    //求距离最近的n个点
    //求n个点的最多归属
};

#endif
