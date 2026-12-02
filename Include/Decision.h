#ifndef __DECISION_H
#define __DECISION_H

#include "Sensor.h"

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
    void show_tree(void);
    TREE_ITEM Check_condition(bitree *condition);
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
