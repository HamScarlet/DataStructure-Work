#pragma once

#include <string>
#include <iostream>

#define LANDMARK_NUM        10
#define alpha               0.75
#define HASH_LEN            (int)(LANDMARK_NUM / alpha)


using namespace std;

typedef struct landmark
{
    string name;
    int hight;
}LANDMARK;

typedef struct hash_node{
    LANDMARK key;
    struct hash_node *next;
}HASH_NODE;


// 地标字典，使用名称字符串为键。数组定位桶，桶内用单链表处理冲突。
class DataLocation
{
    HASH_NODE *hash_table[HASH_LEN] = {0};  // 每个槽位保存对应链表的头结点。

    int hash(string s);

    public:
    DataLocation();
    int Add_node(LANDMARK);
    LANDMARK Find_node(string s);
    void display(LANDMARK);
};