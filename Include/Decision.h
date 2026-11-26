#ifndef __DECISION_H
#define __DECISION_H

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

#endif
