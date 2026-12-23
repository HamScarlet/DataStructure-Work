#include <iostream>
#include "Sensor.h"
#include "test.h"
#include <random>
#include "Map_model.h"
#include "Decision.h"
#include "DataLocation.h"


#ifdef __WIN32
#include <cstdlib>
#endif

using namespace std;

long long tick = 0;

#if(SENSOR_DEBUG)
float SimData[BUFFER_LEN] = {0};
RoundQueue test_queue;
HistoryTrajectory history_trajectory;
#endif

#if MAP_DEBUG
Environmental_map env_map(4,4);
#endif

#if DECISION_DEBUG
Decision_tree decision;
#endif

#if LOCATION_DEBUG
DataLocation location;
#endif

// 初始化本地调试数据，循环队列分支尝试将样本填入缓冲区。
void test_init(void)
{
    #ifdef __WIN32
    system("chcp 65001");
    #endif

    #if(SENSOR_DEBUG)
    Generate_data();
    int i = 0;
    while(!test_queue.fullQueue())
    {
        test_queue.EnQueue(SimData[i]);
        i++;
    }
    test_queue.Display();
    #endif

    #if MAP_DEBUG

    #endif

    cout << "初始化成功" << endl;
}

// 各调试分支分别演示队列与链表、二维数组、决策树和哈希查找。
void test_loop(void)
{
    if(clock() - tick > 1000)
    {

        #if SENSOR_DEBUG
        datatype x ;
        test_queue.DeQueue(x);
        cout << "出队数据" <<x << endl;
        history_trajectory.insert_data(x);
        history_trajectory.display_history_trajectory();
        x++;
        test_queue.EnQueue(x);
        test_queue.Display();
        tick = clock();
        #endif
    }

    #if MAP_DEBUG
    int x, y, state;
    cout << "Enter x y state (state: 0=unknown, 1=occupied, 2=free): ";
    if (cin >> x >> y >> state)
    {
        env_map.input_data(x, y, state);
        env_map.Display();
    }
    else
    {
        cerr << "Invalid input. Enter three integers separated by spaces, for example: 1 2 0" << endl;
    }
    #endif

    #if DECISION_DEBUG
    decision.Make_decision();
    cout << "完成决断" << endl;
    #endif

    #if LOCATION_DEBUG
    LANDMARK landmark;
    cin >> landmark.name >> landmark.hight;
    location.Add_node(landmark);
    string key;
    cin >> key;

    landmark = location.Find_node(key);
    location.display(landmark);
    #endif
}

#if SENSOR_DEBUG
// 生成固定长度的顺序样本，供循环队列演示使用。
void Generate_data(void)
{
    cout << "仿真数据： " << endl;
    for(int i = 0;i < BUFFER_LEN;i++)
    {
        SimData[i] = sqrt(i);
        cout << SimData[i] << ' ';
        if(i%10 == 0) cout << endl;
    }
    cout << endl;
}
#endif
