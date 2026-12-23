#ifndef __MAP_MODEL_H
#define __MAP_MODEL_H

#define MAX_FLOOR       15

// 二维占据栅格，按 map[x][y] 存储单元状态；有效下标可直接索引。
class Environmental_map
{
    typedef enum{
            UNKNOW = 0,
            OCCUPIED,
            FREE,
            ERROR
        }GRID_STATE;

    private:
        GRID_STATE **map;
        int x_size,y_size;

        inline Environmental_map::GRID_STATE** Generate_map(int x,int y);
        inline bool Delete_map(GRID_STATE** discard_map,int x, int y);

    public:
        Environmental_map(int x,int y);
        ~Environmental_map();
        GRID_STATE Read_map(int x,int y);
        int Read_state(int x,int y) const;
        bool Write_map(int x,int y,GRID_STATE state);
        void Display(void);
        void input_data(int x,int y,int state);
};

// 多楼层原型。每层一张二维栅格，按楼层、x、y 组织成逻辑三维结构。
class Multiply_building{
    int story;
    Environmental_map floor[MAX_FLOOR];
    bool checked_story[MAX_FLOOR] = {0};

    public:
    Multiply_building();
    int switch_floor(int);
};

#endif
