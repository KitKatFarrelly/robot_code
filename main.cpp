#include <pigpio.h>
#include "CYdLidar.h"
#include <iostream>
#include <string>
#include <algorithm>
#include <cctype>
#include <core/base/timer.h>
#include <core/common/ydlidar_help.h>

using namespace std;
using namespace ydlidar;

// PIN DEFINITIONS
#define TOUCH_RIGHT 2
#define TOUCH_LEFT 3

#define RIGHT_ENABLE 12
#define LEFT_ENABLE 13

// "Upper" means closer to pin 1 on the H-bridge
#define RIGHT_UPPER 26
#define RIGHT_LOWER 21
#define LEFT_UPPER 20
#define LEFT_LOWER 16

int main(int argc, char *argv[])
{
    int gpio_return = gpioInitialise();
    if(gpio_return < 0)
    {
        return gpio_return;
    }
    
    // Setup pins.
    gpioSetMode(TOUCH_RIGHT, PI_INPUT);
    gpioSetMode(TOUCH_LEFT, PI_INPUT);
    
    gpioSetMode(RIGHT_ENABLE, PI_OUTPUT);
    gpioSetMode(LEFT_ENABLE, PI_OUTPUT);
    gpioSetMode(RIGHT_UPPER, PI_OUTPUT);
    gpioSetMode(LEFT_UPPER, PI_OUTPUT);
    gpioSetMode(RIGHT_LOWER, PI_OUTPUT);
    gpioSetMode(LEFT_LOWER, PI_OUTPUT);

    // Sets direction for each motor
    gpioWrite(RIGHT_UPPER, 1);
    gpioWrite(RIGHT_LOWER, 0);
    gpioWrite(LEFT_UPPER, 1);
    gpioWrite(LEFT_LOWER, 0);

    while (ydlidar::os_isOk())
    {
        gpioWrite(RIGHT_ENABLE, gpioRead(TOUCH_RIGHT));
        gpioWrite(LEFT_ENABLE, gpioRead(TOUCH_LEFT));
    }

    gpioTerminate();
    return 0;
}