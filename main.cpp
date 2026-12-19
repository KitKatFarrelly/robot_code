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

// "Upper" means forward when on
#define RIGHT_UPPER 26
#define RIGHT_LOWER 21
#define LEFT_UPPER 16
#define LEFT_LOWER 20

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

    // init system signal
    ydlidar::os_init();

    CYdLidar laser;
    //////////////////////string property/////////////////
    /// Lidar ports
    std::map<std::string, std::string> ports = ydlidar::lidarPortList();
    std::string port = "/dev/ttyUSB0";
    if(!ports.empty()) {
        port = ports.begin()->second;
    }
    /// lidar port
    laser.setlidaropt(LidarPropSerialPort, port.c_str(), port.size());
    /// ignore array
    std::string ignore_array;
    ignore_array.clear();
    laser.setlidaropt(LidarPropIgnoreArray, ignore_array.c_str(),
                        ignore_array.size());

    //////////////////////int property/////////////////
    /// lidar baudrate
    int optval = 128000;
    laser.setlidaropt(LidarPropSerialBaudrate, &optval, sizeof(int));
    /// tof lidar
    optval = TYPE_TRIANGLE;
    laser.setlidaropt(LidarPropLidarType, &optval, sizeof(int));
    /// device type
    optval = YDLIDAR_TYPE_SERIAL;
    laser.setlidaropt(LidarPropDeviceType, &optval, sizeof(int));
    /// sample rate
    optval = 5;
    laser.setlidaropt(LidarPropSampleRate, &optval, sizeof(int));
    /// abnormal count
    optval = 4;
    laser.setlidaropt(LidarPropAbnormalCheckCount, &optval, sizeof(int));
    /// Intenstiy bit count
    optval = 10;
    laser.setlidaropt(LidarPropIntenstiyBit, &optval, sizeof(int));

    //////////////////////bool property/////////////////
    /// fixed angle resolution
    bool b_optvalue = false;
    laser.setlidaropt(LidarPropFixedResolution, &b_optvalue, sizeof(bool));
    /// rotate 180
    b_optvalue = false;
    laser.setlidaropt(LidarPropReversion, &b_optvalue, sizeof(bool));
    /// Counterclockwise
    b_optvalue = false;
    laser.setlidaropt(LidarPropInverted, &b_optvalue, sizeof(bool));
    b_optvalue = true;
    laser.setlidaropt(LidarPropAutoReconnect, &b_optvalue, sizeof(bool));
    /// one-way communication
    b_optvalue = true;
    laser.setlidaropt(LidarPropSingleChannel, &b_optvalue, sizeof(bool));
    /// intensity
    b_optvalue = false;
    laser.setlidaropt(LidarPropIntenstiy, &b_optvalue, sizeof(bool));
    /// Motor DTR
    b_optvalue = true;
    laser.setlidaropt(LidarPropSupportMotorDtrCtrl, &b_optvalue, sizeof(bool));
    /// HeartBeat
    b_optvalue = false;
    laser.setlidaropt(LidarPropSupportHeartBeat, &b_optvalue, sizeof(bool));

    //////////////////////float property/////////////////
    /// unit: °
    float f_optvalue = 180.0f;
    laser.setlidaropt(LidarPropMaxAngle, &f_optvalue, sizeof(float));
    f_optvalue = -180.0f;
    laser.setlidaropt(LidarPropMinAngle, &f_optvalue, sizeof(float));
    /// unit: m
    f_optvalue = 64.f;
    laser.setlidaropt(LidarPropMaxRange, &f_optvalue, sizeof(float));
    f_optvalue = 0.05f;
    laser.setlidaropt(LidarPropMinRange, &f_optvalue, sizeof(float));
    /// unit: Hz
    f_optvalue = 5.0;
    laser.setlidaropt(LidarPropScanFrequency, &f_optvalue, sizeof(float));

    // initialize SDK and LiDAR
    bool ret = laser.initialize();
    if (ret) {//success
        //Start the device scanning routine which runs on a separate thread and enable motor.
        ret = laser.turnOn();
    } else {
        fprintf(stderr, "%s\n", laser.DescribeError());
        fflush(stderr);
    }

    int last_right_touch = gpioRead(TOUCH_RIGHT);
    int last_left_touch = gpioRead(TOUCH_LEFT);

    unsigned long long last_right_change = 0;
    unsigned long long last_left_change = 0;

    while (ret && ydlidar::os_isOk())
    {
        
        // Laser scan example
        LaserScan scan;
        if (!laser.doProcessSimple(scan))
        {
            continue;
        }
        // Do checks on the touch sensors
        int right_in = gpioRead(TOUCH_RIGHT);
        gpioWrite(RIGHT_ENABLE, (scan.stamp - last_right_change < 1000));
        if(right_in == 1 && last_right_touch == 0)
        {
            last_right_change = scan.stamp;
        }
        last_right_touch = right_in;
        int left_in = gpioRead(TOUCH_LEFT);
        gpioWrite(LEFT_ENABLE, (scan.stamp - last_left_change < 1000));
        if(left_in == 1 && last_left_touch == 0)
        {
            last_left_change = scan.stamp;
        }
        last_left_touch = left_in;
        cout << "right:" << last_right_change << ", left: " << last_left_change << endl;
    }

    // Stop the device scanning thread and disable motor.
    laser.turnOff();
    // Uninitialize the SDK and Disconnect the LiDAR.
    laser.disconnecting();

    gpioWrite(RIGHT_ENABLE, 0);
    gpioWrite(LEFT_ENABLE, 0);

    gpioWrite(RIGHT_UPPER, 0);
    gpioWrite(RIGHT_LOWER, 0);
    gpioWrite(LEFT_UPPER, 0);
    gpioWrite(LEFT_LOWER, 0);

    gpioTerminate();
    return 0;
}