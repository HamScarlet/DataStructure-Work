#include <iostream>
#include "Sensor.h"
#include "test.h"

int main(void)
{
    test_init();


    while(1)
    {
        test_loop();
    }


    return 0;
}
