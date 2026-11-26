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

bool RoundQueue::EnQueue(datatype x)
{
	if(this->fullQueue()) {
		clog << "队列已满，数据被覆盖" << endl;
		this->rear = (rear + 1)%BUFFER_LEN;
		data_buffer[rear] = x;
		this->front++;
		return true;
	}
	this->rear = (rear + 1)%BUFFER_LEN;
	data_buffer[rear] = x;
	return true;
}

bool RoundQueue::DeQueue(datatype &x)
{
	if(this->voidQueue()) {
		cerr << "出队失败" << endl;
		return false;
	}
	this->front = (front + 1)%BUFFER_LEN;
	x = data_buffer[front];
	return true;
}

bool RoundQueue::GetFront(datatype &x)
{
	if(this->voidQueue()) {
		cerr << "空队列" << endl;
		return false;
	}
	x = data_buffer[(front + 1)%BUFFER_LEN];
	return true;
}

void RoundQueue::Display(void)
{
	int i = front;
	cout << "队列数据：" << endl;
	while(i != rear)
	{
		
		i = (i + 1)%BUFFER_LEN;
		cout << data_buffer[i] << ' ';
	}
	cout << endl;
}

int RoundQueue::Len(void)
{
	return (rear - front)%BUFFER_LEN;
}

