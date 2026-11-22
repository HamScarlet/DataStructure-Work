#include <iostream>
#include "Sensor.h"
#include "test.hpp"

int main(void)
{
    test_init();

    while(1)
    {
        test_loop();
    }
}