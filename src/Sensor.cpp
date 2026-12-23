#include "Sensor.h"
#include <iostream>

using namespace std;

RoundQueue::RoundQueue(void)
{
	rear = 0;
	front = 0;
	clog << "Queue has been inited" << endl;
}
bool RoundQueue::voidQueue(void)
{
	return rear == front;
}

bool RoundQueue::fullQueue(void)
{
	return (rear+1) % BUFFER_LEN == front ;
}

// 取模使下标循环。队满时淘汰最早入队的样本，入队和出队均为 O(1)。
bool RoundQueue::EnQueue(RADAR x)
{
	if(this->fullQueue()) {
		clog << "队列已满，数据被覆盖" << endl;
		this->rear = (rear + 1) % BUFFER_LEN;
		data_buffer[rear] = x;
		this->front = (front + 1) % BUFFER_LEN;
		return true;
	}
	this->rear = (rear + 1)%BUFFER_LEN;
	data_buffer[rear] = x;
	return true;
}

bool RoundQueue::DeQueue(RADAR &x)
{
	if(this->voidQueue()) {
		cerr << "出队失败" << endl;
		return false;
	}
	this->front = (front + 1)%BUFFER_LEN;
	x = data_buffer[front];
	return true;
}

bool RoundQueue::GetFront(RADAR &x)
{
	if(this->voidQueue()) {
		cerr << "空队列" << endl;
		return false;
	}
	x = data_buffer[(front + 1)%BUFFER_LEN];
	return true;
}

// 遍历有效队列区间求最小值，耗时 O(n)，不改变 FIFO 顺序。
bool RoundQueue::GetMinX(float &x) const
{
	if (rear == front)
		return false;

	int i = (front + 1) % BUFFER_LEN;
	const int end = (rear + 1) % BUFFER_LEN;
	x = data_buffer[i].x;
	while (i != end)
	{
		if (data_buffer[i].x < x)
			x = data_buffer[i].x;
		i = (i + 1) % BUFFER_LEN;
	}
	return true;
}

void RoundQueue::Display(void)
{
	int i = front;
	cout << "队列数据：" << endl;
	while(i != rear)
	{
		
		i = (i + 1)%BUFFER_LEN;
		cout << '('<<data_buffer[i].x <<data_buffer[i].y << ')' << ' ';
	}
	cout << endl;
}

int RoundQueue::Len(void)
{
	return (rear - front + BUFFER_LEN) % BUFFER_LEN;
}

HistoryTrajectory::HistoryTrajectory()
{
	head = new DUAL_LIST;

	head->pre = head;
	head->succ = head;
	rear = head;
	len = 0;
}

bool HistoryTrajectory::insert_data(datatype data)
{
	if(len == MAX_DISTORY_DATA)
	{
		cerr << "历史数据过多" << endl;
		return false;
	}
	// 在哨兵后头插，只改相邻节点指针，耗时 O(1)。
	DUAL_LIST *p = new DUAL_LIST;
	p->time = time(NULL);
	p->data = data;
	p->succ = head->succ;
	head->succ->pre = p;
	p->pre = head;
	head->succ = p;
	if(len == 0)
	{
		rear = p;
	}
	len++;
	return true;
}

// 从最新样本沿后继指针向前遍历，回到哨兵时结束。
void HistoryTrajectory::display_history_trajectory(void)
{
	DUAL_LIST *p = head;
	p = p->succ;
	cout << "历史数据: " << endl;
	while(p != head)
	{
		struct tm *t = localtime(&p->time);
		char buf[80];
		strftime(buf,80,"%Y-%m-%d %H:%M:%S : ",t);
		cout << buf << p->data << endl;
		p = p->succ;
	}
}
