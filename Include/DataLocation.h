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


class DataLocation
{
    HASH_NODE *hash_table[HASH_LEN] = {0};

    int hash(string s);

    public:
    DataLocation();
    int Add_node(LANDMARK);
    LANDMARK Find_node(string s);
    void display(LANDMARK);
};