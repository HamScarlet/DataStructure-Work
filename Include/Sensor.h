#pragma once

#include <ctime>

#define BUFFER_LEN		10
#define MAX_DISTORY_DATA	1024
typedef float datatype;

typedef struct{
	float x,y,z;
}LOCATION_DATA;

typedef struct{
	float x,y;
}RADAR;

// 顺序表实现的循环队列，用于缓存最近若干帧的前方净空样本。
class RoundQueue
{
	private:
	RADAR data_buffer[BUFFER_LEN] = {0};
	int rear,front;  // rear 指向队尾，front 指向队首前一格；留一格区分队满和队空。
	int max_queue_len = BUFFER_LEN - 1;

	public:
	RoundQueue(void);
	bool voidQueue(void);
	bool fullQueue(void);
	bool EnQueue(RADAR x);
	bool DeQueue(RADAR &x);
	bool GetFront(RADAR &x);
	bool GetMinX(float &x) const;
	void Display(void);
	int Len(void);
};

// 带哨兵的双向循环链表，保存时间戳和轨迹样本值，当前用于调试模块。
class HistoryTrajectory
{

	typedef struct dual_linkList
	{
		time_t time;
		datatype data;
		struct dual_linkList *pre,*succ;
 	}DUAL_LIST;

	DUAL_LIST *head,*rear;
	int len;

	public:
	HistoryTrajectory();
	bool insert_data(datatype);
	void display_history_trajectory(void);
};

class Sensor
{
	class RoundQueue Sensor_queue;
	class HistoryTrajectory history_trajectory;
};

