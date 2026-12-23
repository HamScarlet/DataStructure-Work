#include "Map_model.h"

#include <iostream>
#include <new>
#include <string>

using namespace std;

inline Environmental_map::GRID_STATE** Environmental_map::Generate_map(int x, int y)
{
    if (x <= 0 || y <= 0)
    {
        cerr << "Map dimensions must be greater than zero." << endl;
        return nullptr;
    }

    // 动态分配二维数组，值初始化让新栅格默认为未知。
    GRID_STATE** new_map = nullptr;
    int allocated_rows = 0;
    try
    {
        new_map = new GRID_STATE*[x]();
        for (; allocated_rows < x; ++allocated_rows)
            new_map[allocated_rows] = new GRID_STATE[y]();
    }
    catch (const bad_alloc&)
    {
        for (int i = 0; i < allocated_rows; ++i)
            delete[] new_map[i];
        delete[] new_map;
        cerr << "Unable to allocate map memory." << endl;
        return nullptr;
    }
    return new_map;
}

inline bool Environmental_map::Delete_map(GRID_STATE** discard_map, int x, int)
{
    if (!discard_map)
        return true;
    for (int i = 0; i < x; ++i)
        delete[] discard_map[i];
    delete[] discard_map;
    return true;
}

Environmental_map::Environmental_map(int x = 4, int y = 4)
{
    map = Generate_map(x, y);
    x_size = map ? x : 0;
    y_size = map ? y : 0;
    if (map)
        clog << "Map generated successfully (" << x_size << " x " << y_size << ")." << endl;
}

Environmental_map::~Environmental_map()
{
    Delete_map(map, x_size, y_size);
}

Environmental_map::GRID_STATE Environmental_map::Read_map(int x, int y)
{
    if (!map || x < 0 || y < 0 || x >= x_size || y >= y_size)
    {
        cerr << "Map read is out of bounds." << endl;
        return ERROR;
    }
    return map[x][y];
}

int Environmental_map::Read_state(int x, int y) const
{
    if (!map || x < 0 || y < 0 || x >= x_size || y >= y_size)
        return static_cast<int>(ERROR);
    return static_cast<int>(map[x][y]);
}

bool Environmental_map::Write_map(int x, int y, GRID_STATE state)
{
    if (x < 0 || y < 0)
    {
        cerr << "Map coordinates cannot be negative." << endl;
        return false;
    }

    if (!map)
    {
        const int new_x_size = x + 1;
        const int new_y_size = y + 1;
        map = Generate_map(new_x_size, new_y_size);
        if (!map)
            return false;
        x_size = new_x_size;
        y_size = new_y_size;
    }
    else if (x >= x_size || y >= y_size)
    {
        const int new_x_size = (x >= x_size) ? x + 1 : x_size;
        const int new_y_size = (y >= y_size) ? y + 1 : y_size;
        // 超出现有容量时重新分配，逐格复制原地图后再切换存储区。
        GRID_STATE** expanded_map = Generate_map(new_x_size, new_y_size);
        if (!expanded_map)
            return false;

        for (int i = 0; i < x_size; ++i)
            for (int j = 0; j < y_size; ++j)
                expanded_map[i][j] = map[i][j];

        Delete_map(map, x_size, y_size);
        map = expanded_map;
        x_size = new_x_size;
        y_size = new_y_size;
    }

    map[x][y] = state;
    return true;
}

// 按 y 逐行、x 逐列走访二维数组，将状态映射为可读文本。
void Environmental_map::Display(void)
{
    if (!map)
    {
        cerr << "Map has not been initialized." << endl;
        return;
    }

    const string border(7 * x_size + 1, '-');
    for (int y = 0; y < y_size; ++y)
    {
        cout << border << endl;
        for (int x = 0; x < x_size; ++x)
        {
            const char* info = "未知";
            switch (map[x][y])
            {
            case FREE:      info = "空闲"; break;
            case OCCUPIED:  info = "占用"; break;
            case UNKNOW:    info = "未知"; break;
            default:        info = "错误"; break;
            }
            cout << "| " << info << ' ';
        }
        cout << '|' << endl;
    }
    cout << border << endl;
}

void Environmental_map::input_data(int x, int y, int state)
{
    GRID_STATE grid_state;
    switch (state)
    {
    case 0: grid_state = UNKNOW; break;
    case 1: grid_state = OCCUPIED; break;
    case 2: grid_state = FREE; break;
    default:
        cerr << "State must be 0 (unknown), 1 (occupied), or 2 (free)." << endl;
        return;
    }
    Write_map(x, y, grid_state);
}


Multiply_building::Multiply_building()
{
    story = 1;
}


// 楼层编号从 1 开始，使用 f - 1 定位楼层记录。
int Multiply_building::switch_floor(int f)
{
    if(checked_story[f-1] == false) 
    {
        //floor[f-1] = &Environmental_map();
        checked_story[f-1] == true;
    }
    story = f;
    clog << "已到达" << story << "层" << endl;
    return story;
}
