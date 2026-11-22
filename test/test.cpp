#include <iostream>
#include "Sensor.h"
#include "test.hpp"
#include <random>
#ifdef __WIN32
#include <cstdlib>
#endif

using namespace std;

long long tick = 0;

float SimData[BUFFER_LEN] = {0};
RoundQueue test_queue;

void test_init(void)
{
    #ifdef __WIN32
    system("chcp 65001");
    #endif

    Generate_data();
    int i = 0;
    while(!test_queue.fullQueue())
    {
        test_queue.EnQueue(SimData[i]);
        i++;
    }
    test_queue.Display();
}

void test_loop(void)
{
    if(clock() - tick > 1000)
    {
        datatype x ;
        test_queue.DeQueue(x);
        cout << "出队数据" <<x << endl;
        x++;
        test_queue.EnQueue(x);
        test_queue.Display();
        tick = clock();
    }
}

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