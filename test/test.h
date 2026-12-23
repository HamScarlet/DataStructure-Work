#ifndef __TEST_H
#define __TEST_H

// 按模块启用本地调试入口，默认全部关闭。
#define SENSOR_DEBUG    0
#define MAP_DEBUG       0
#define DECISION_DEBUG  0
#define LOCATION_DEBUG  0

void test_init(void);
void test_loop(void);
void Generate_data(void);

#endif
