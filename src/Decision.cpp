#include "Decision.h"
#include "test.h"
#include <iostream>
//#include <matplotlibcpp.h>

using namespace std;

Decision_tree::Decision_tree(void)
{
    root = new bitree;
    root->info = BLOCKED;
    root->false_child = nullptr;
    root->true_child = nullptr;
    bitree *queue[TABLE_LEN] = {0};
    int front = 0,rear = 0;
    queue[0] = root;
    for(int i = 1;i < TABLE_LEN;i++)
    {
        rear++;
        queue[rear] = new bitree;
        queue[rear]->info = Condition_table[i];
        queue[rear]->true_child = nullptr;
        queue[rear]->false_child = nullptr;

        int parent_index = (i+1)/2 - 1;
        if(i & 1)
        {
            
            queue[parent_index]->false_child = queue[rear];
        }
        else{
            queue[parent_index]->true_child = queue[rear];
            front++;
        }
    }
    clog << "决策树建立成功" << endl;
}

TREE_ITEM Decision_tree::Check_condition(bitree *condition)
{
    if(condition == nullptr) return NO_MEAN;
    if(condition->true_child == nullptr && condition->false_child == nullptr)
    {
        return condition->info;
    }

    TREE_ITEM state = condition->info;
    switch(state)
    {
        #if DECISION_DEBUG
        char ans;
        case BLOCKED:
            cout << "道路堵塞？[y/n]" << endl;
            cin >> ans;
            (ans == 'y')? state = Check_condition(condition->true_child):state = Check_condition(condition->false_child);
            break;
        case GOAL_REACHED:
            cout << "到达目标？[y/n]" << endl;
            cin >> ans;
            (ans == 'y')? state = Check_condition(condition->true_child):state = Check_condition(condition->false_child);
            break;
        case LEFT_CLEAR:
            cout << "左方通畅？[y/n]" << endl;
            cin >> ans;
            (ans == 'y')? state = Check_condition(condition->true_child):state = Check_condition(condition->false_child);
            break;
        case RIGHT_CLEAR:
            cout << "右方通畅？[y/n]" << endl;
            cin >> ans;
            (ans == 'y')? state = Check_condition(condition->true_child):state = Check_condition(condition->false_child);
            break;
        case NO_MEAN:
            return NO_MEAN;
        #else
        case BLOCKED:
            break;
        case GOAL_REACHED:
            break;
        case LEFT_CLEAR:
            break;
        case RIGHT_CLEAR:
            break;
        #endif
    }
    return state;
}

TREE_ITEM Decision_tree::Make_decision(void)
{
    TREE_ITEM decision =  Check_condition(root);
    switch (decision)
    {
        #if DECISION_DEBUG
        case FORWARD:
            cout << "前进" << endl;
            break;
        case STOP:
            cout << "停止" << endl;
            break;
        case BACKWARD:
            cout << "后退" << endl;
            break;
        case TURN_LEFT:
            cout << "左转" << endl;
            break;
        case TURN_RIGHT:
            cout << "右转" << endl;
            break;
        
        default:
            break;
        #else
        case FORWARD:

            break;
        case STOP:

            break;
        case BACKWARD:
            
            break;
        case TURN_LEFT:
            
            break;
        case TURN_RIGHT:
            
            break;
        
        default:
            break;
        #endif
    }
    return decision;
}

KD_Tree::KD_Tree(void)
{
    root = nullptr;
}

void KD_Tree::Add_data(RADAR data)
{
    if(root == nullptr)
    {
        root = new node;
        root->data = data;
        root->lchild = nullptr;
        root->rchild = nullptr;
        return;
    }

    node *p = root,*q;
    int tag = 1;
    int flag = 0;
    while(p)
    {
        float feature_data = (tag == 1)? data.x:data.y;
        float featuer_cmp = (tag == 1)? p->data.x:p->data.y;

        q = p;

        if(feature_data < featuer_cmp)
        {
            p = p->lchild;
            flag = 1;
        }
        else{
            p = p->rchild;
            flag = 2;
        }

        tag = -tag;
    }

    if(flag == 1)
    {
        q->lchild = new node;
        p = q->lchild;
    }
    else{
        q->rchild = new node;
        p = q->rchild;
    }

    p->data = data;
    p->lchild = nullptr;
    p->rchild = nullptr;

    return;
}