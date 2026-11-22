#pragma once

#define BUFFER_LEN		10
typedef float datatype;

class RoundQueue
{
	private:
	float data_buffer[BUFFER_LEN] = {0};
	int rear,front;
	int max_queue_len = BUFFER_LEN - 1;

	public:
	RoundQueue(void);
	bool voidQueue(void);
	bool fullQueue(void);
	bool EnQueue(datatype x);
	bool DeQueue(datatype &x);
	bool GetFront(datatype &x);
	void Display(void);
	int Len(void);
};

class Sensor
{
	class RoundQueue Sensor_queue;
};

