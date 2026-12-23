#include "DataLocation.h"

DataLocation::DataLocation()
{
    for(int i = 0;i < HASH_LEN;i++)
    {
        hash_table[i] = new HASH_NODE;
        hash_table[i] -> next = nullptr;
    }
}

// 对字符串逐字符累乘并取模，计算其哈希桶下标。
int DataLocation::hash(string s)
{
    int hash_val=1,i=0;
    char c = s[0];
    while(c != '\0')
    {
        hash_val *= c;
        c = s[++i];
    }

    hash_val %= HASH_LEN;
    return hash_val;
}

// 链地址法：顺序查找桶内同名地标，找到则覆盖，否则在链尾追加。
int DataLocation::Add_node(LANDMARK landmark)
{
    string key = landmark.name;
    int index = hash(key);
    HASH_NODE *p = hash_table[index];
    while(p->next)
    {
        p = p->next;
        if(p->key.name == key) 
        {
            p->key = landmark;
            return index;
        }
    }
    p->next = new HASH_NODE;
    p->next->key = landmark;
    p->next->next = nullptr;
    return index;
}

// 查找只遍历目标桶。未命中时创建高度为 0 的默认地标。
LANDMARK DataLocation::Find_node(string s)
{
    int index = hash(s);
    HASH_NODE *p = hash_table[index];
    while(p->next)
    {
        p = p->next;
        if(p->key.name == s) return p->key;
    }

    clog << "not find" << endl;

    LANDMARK new_land;
    new_land.name = s;
    new_land.hight = 0;
    index = Add_node(new_land);

    clog << "new landmark has been created" << endl;
    return new_land;
}

void DataLocation::display(LANDMARK l)
{
    cout << l.name << ':' << l.hight << 'm' << endl;
}