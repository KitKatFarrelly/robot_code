#include <pigpio.h>
#include "CYdLidar.h"
#include <iostream>
#include <string>
#include <algorithm>
#include <cctype>
#include <core/base/timer.h>
#include <core/common/ydlidar_help.h>
#include <chrono>
#include <random>
#include <ncurses.h>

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

typedef enum
{
    mood_happy = 0, // one of two "normal" states
    mood_hide = 1, // one of two "normal" states
    mood_upset = 2, // entered after exiting pet state or touched while in hide state.
    mood_pet = 3, // entered if touched while in happy or freeze state.
    mood_freeze = 4, // entered if someone is in personal space in happy state
    mood_remote = 5, // remote control state. exits to happy.
} robot_mood_t;

static bool s_turning_around = false;
static uint64_t s_turning_around_timer = 0;

static robot_mood_t handle_laser_moods(LaserScan scan, robot_mood_t robot_mood)
{
    // handle laser scan states
    float range_at_zero = 0.0;
    float range_at_minus_half_rad = 0.0;
    float range_at_plus_half_rad = 0.0;
    float range_at_minus_rad = 0.0;
    float range_at_plus_rad = 0.0;
    float freeze_angle = 0.0;
    float first_freeze_angle = 0.0;
    uint64_t now = chrono::duration_cast<chrono::milliseconds>(chrono::system_clock::now().time_since_epoch()).count();
    for(auto scan_point: scan.points)
    {
        if(scan_point.range == 0.0)
        {
            // freeze response
            // checks if 1.0 rads have no data.
            if(first_freeze_angle != 0.0 && scan_point.angle - first_freeze_angle > 1.0)
            {
                freeze_angle = (first_freeze_angle + scan_point.angle) / 2.0;
                break;
            }
            else if(first_freeze_angle == 0.0)
            {
                first_freeze_angle = scan_point.angle;
            }
        }
        else
        {
            first_freeze_angle = 0.0;
        }
        if(scan_point.angle > -0.1 && scan_point.angle < 0.1 && scan_point.range > 0.0 && (range_at_zero > scan_point.range || range_at_zero == 0.0))
        {
            range_at_zero = scan_point.range;
        }
        if(scan_point.angle > -0.6 && scan_point.angle < -0.1 && scan_point.range > 0.0 && (range_at_minus_half_rad > scan_point.range || range_at_minus_half_rad == 0.0))
        {
            range_at_minus_half_rad = scan_point.range;
        }
        if(scan_point.angle > 0.1 && scan_point.angle < 0.6 && scan_point.range > 0.0 && (range_at_plus_half_rad > scan_point.range || range_at_plus_half_rad == 0.0))
        {
            range_at_plus_half_rad = scan_point.range;
        }
        if(scan_point.angle > 0.6 && scan_point.angle < 1.1 && scan_point.range > 0.0 && (range_at_plus_rad > scan_point.range || range_at_plus_rad == 0.0))
        {
            range_at_plus_rad = scan_point.range;
        }
        if(scan_point.angle > -1.1 && scan_point.angle < -0.6 && scan_point.range > 0.0 && (range_at_minus_rad > scan_point.range || range_at_minus_rad == 0.0))
        {
            range_at_minus_rad = scan_point.range;
        }
    }
    if(s_turning_around)
    {
        cout << "turning around " << "\r" << endl;
        if(now - s_turning_around_timer < 1000)
        {
            gpioWrite(LEFT_ENABLE, 0);
            gpioWrite(RIGHT_ENABLE, 0);
            // backwards
            gpioWrite(RIGHT_UPPER, 0);
            gpioWrite(RIGHT_LOWER, 1);
            gpioWrite(LEFT_UPPER, 0);
            gpioWrite(LEFT_LOWER, 1);
            gpioWrite(LEFT_ENABLE, 1);
            gpioWrite(RIGHT_ENABLE, 1);
        }
        else if(now - s_turning_around_timer < 1300)
        {
            gpioWrite(LEFT_ENABLE, 0);
            gpioWrite(RIGHT_ENABLE, 0);
            // Turn hard right
            gpioWrite(RIGHT_UPPER, 0);
            gpioWrite(RIGHT_LOWER, 1);
            gpioWrite(LEFT_UPPER, 1);
            gpioWrite(LEFT_LOWER, 0);
            gpioWrite(LEFT_ENABLE, 1);
            gpioWrite(RIGHT_ENABLE, 1);
        }
        else
        {
            s_turning_around = false;
        }
    }
    else if(freeze_angle != 0.0)
    {
        // If mood is hide or upset, move away from the object
        // If mood is happy, put in freeze state
        gpioWrite(LEFT_ENABLE, 0);
        gpioWrite(RIGHT_ENABLE, 0);
        switch(robot_mood)
        {
            case mood_happy:
            {
                return mood_freeze;
            }
            case mood_hide:
            case mood_upset:
            {
                if(freeze_angle < -0.6)
                {
                    // Turn hard left
                    gpioWrite(RIGHT_UPPER, 1);
                    gpioWrite(RIGHT_LOWER, 0);
                    gpioWrite(LEFT_UPPER, 0);
                    gpioWrite(LEFT_LOWER, 1);
                    gpioWrite(LEFT_ENABLE, 1);
                    gpioWrite(RIGHT_ENABLE, 1);
                }
                else if(freeze_angle < -0.3)
                {
                    // Turn soft left backward
                    gpioWrite(LEFT_UPPER, 0);
                    gpioWrite(LEFT_LOWER, 1);
                    gpioWrite(LEFT_ENABLE, 1);
                }
                else if(freeze_angle > 0.3)
                {
                    // Turn soft right backward
                    gpioWrite(RIGHT_UPPER, 0);
                    gpioWrite(RIGHT_LOWER, 1);
                    gpioWrite(RIGHT_ENABLE, 1);
                }
                else if(freeze_angle > 0.6)
                {
                    // Turn hard right
                    gpioWrite(RIGHT_UPPER, 0);
                    gpioWrite(RIGHT_LOWER, 1);
                    gpioWrite(LEFT_UPPER, 1);
                    gpioWrite(LEFT_LOWER, 0);
                    gpioWrite(LEFT_ENABLE, 1);
                    gpioWrite(RIGHT_ENABLE, 1);
                }
                else
                {
                    // Straight backwards
                    gpioWrite(RIGHT_UPPER, 0);
                    gpioWrite(RIGHT_LOWER, 1);
                    gpioWrite(LEFT_UPPER, 0);
                    gpioWrite(LEFT_LOWER, 1);
                    gpioWrite(LEFT_ENABLE, 1);
                    gpioWrite(RIGHT_ENABLE, 1);
                }
                break;
            }
            default:
            {
                break;
            }
        }
    }
    else
    {
        // If mood is hide, turn towards whatever is closest
        // If mood is happy or upset, turn away from whatever is closest
        int turn_dir = 0;
        gpioWrite(LEFT_ENABLE, 0);
        gpioWrite(RIGHT_ENABLE, 0);
        switch(robot_mood)
        {
            case mood_happy:
            case mood_upset:
            {
                cout << "range: " << range_at_zero << ", " << range_at_minus_half_rad << ", " << range_at_plus_half_rad << "\r" << endl;
                if(range_at_zero < 0.5 || range_at_minus_half_rad < 0.4 || range_at_plus_half_rad < 0.4)
                {
                    if(range_at_zero < 0.2 || range_at_minus_half_rad < 0.15 || range_at_plus_half_rad < 0.15)
                    {
                        // activate the turn around script here
                        s_turning_around = true;
                        s_turning_around_timer = now;
                    }
                    else if(range_at_minus_half_rad != 0.0 && range_at_plus_half_rad != 0.0)
                    {
                        if(range_at_minus_half_rad < range_at_plus_half_rad)
                        {
                            // turn right if objects on left are closer
                            turn_dir = 1;
                        }
                        else
                        {
                            turn_dir = -1;
                        }
                    }
                }
                if(turn_dir < 0) // turn left
                {
                    cout << "turning left " << "\r" << endl;
                    gpioWrite(RIGHT_UPPER, 1);
                    gpioWrite(RIGHT_LOWER, 0);
                    gpioWrite(LEFT_UPPER, 0);
                    gpioWrite(LEFT_LOWER, 1);
                    gpioWrite(RIGHT_ENABLE, 1);
                    if(range_at_zero < 0.3)
                    {
                        gpioWrite(LEFT_ENABLE, 1);
                    }
                }
                else if(turn_dir > 0) // turn right
                {
                    cout << "turning right " << "\r" << endl;
                    gpioWrite(RIGHT_UPPER, 0);
                    gpioWrite(RIGHT_LOWER, 1);
                    gpioWrite(LEFT_UPPER, 1);
                    gpioWrite(LEFT_LOWER, 0);
                    gpioWrite(LEFT_ENABLE, 1);
                    if(range_at_zero < 0.3)
                    {
                        gpioWrite(RIGHT_ENABLE, 1);
                    }
                }
                else // straight
                {
                    if(range_at_zero < 0.3) // backwards
                    {
                        gpioWrite(RIGHT_UPPER, 0);
                        gpioWrite(RIGHT_LOWER, 1);
                        gpioWrite(LEFT_UPPER, 0);
                        gpioWrite(LEFT_LOWER, 1);
                    }
                    else
                    {
                        gpioWrite(RIGHT_UPPER, 1);
                        gpioWrite(RIGHT_LOWER, 0);
                        gpioWrite(LEFT_UPPER, 1);
                        gpioWrite(LEFT_LOWER, 0);
                    }
                    gpioWrite(LEFT_ENABLE, 1);
                    gpioWrite(RIGHT_ENABLE, 1);
                }
                break;
            }
            case mood_hide:
            {
                if(range_at_zero > 0.3 || range_at_minus_half_rad > 0.3 || range_at_plus_half_rad > 0.3)
                {
                    if(range_at_minus_half_rad < range_at_plus_half_rad)
                    {
                        // turn right if objects on left are closer
                        turn_dir = 1;
                    }
                    else
                    {
                        turn_dir = -1;
                    }
                }
                if(turn_dir > 0 || (range_at_zero < 0.2 && turn_dir < 0)) // turn left
                {
                    gpioWrite(RIGHT_UPPER, 1);
                    gpioWrite(RIGHT_LOWER, 0);
                    gpioWrite(LEFT_UPPER, 0);
                    gpioWrite(LEFT_LOWER, 1);
                    gpioWrite(RIGHT_ENABLE, 1);
                    if(range_at_zero < 0.3)
                    {
                        gpioWrite(LEFT_ENABLE, 1);
                    }
                }
                else if(turn_dir < 0 || (range_at_zero < 0.2 && turn_dir > 0)) // turn right
                {
                    gpioWrite(RIGHT_UPPER, 0);
                    gpioWrite(RIGHT_LOWER, 1);
                    gpioWrite(LEFT_UPPER, 1);
                    gpioWrite(LEFT_LOWER, 0);
                    gpioWrite(LEFT_ENABLE, 1);
                    if(range_at_zero < 0.3)
                    {
                        gpioWrite(RIGHT_ENABLE, 1);
                    }
                }
                else // straight
                {
                    if(range_at_zero < 0.2) // backwards
                    {
                        gpioWrite(RIGHT_UPPER, 0);
                        gpioWrite(RIGHT_LOWER, 1);
                        gpioWrite(LEFT_UPPER, 0);
                        gpioWrite(LEFT_LOWER, 1);
                        gpioWrite(LEFT_ENABLE, 1);
                        gpioWrite(RIGHT_ENABLE, 1);
                    }
                    else if(range_at_zero > 0.4)
                    {
                        gpioWrite(RIGHT_UPPER, 1);
                        gpioWrite(RIGHT_LOWER, 0);
                        gpioWrite(LEFT_UPPER, 1);
                        gpioWrite(LEFT_LOWER, 0);
                        gpioWrite(LEFT_ENABLE, 1);
                        gpioWrite(RIGHT_ENABLE, 1);
                    }
                }
                break;
            }
            default:
            {
                break;
            }
        }
    }
    return robot_mood;
}

int main(int argc, char *argv[])
{
    int gpio_return = gpioInitialise();
    if(gpio_return < 0)
    {
        return gpio_return;
    }

    initscr();
    timeout(1);
    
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

    bool laser_on_state = false;

    // initialize SDK and LiDAR
    bool ret = laser.initialize();
    if (ret) {//success
        //Start the device scanning routine which runs on a separate thread and enable motor.
        ret = laser.turnOn();
        laser_on_state = true;
    } else {
        fprintf(stderr, "%s\n", laser.DescribeError());
        fflush(stderr);
    }

    int last_right_touch = gpioRead(TOUCH_RIGHT);
    int last_left_touch = gpioRead(TOUCH_LEFT);

    uint64_t last_right_change = 0;
    uint64_t last_left_change = 0;

    robot_mood_t robot_mood = mood_happy;

    std::random_device rd;  // a seed source for the random number engine
    std::mt19937 gen(rd()); // mersenne_twister_engine seeded with rd()
    std::uniform_int_distribution<> distrib(0, 120000);
    std::uniform_int_distribution<> twitch(0, 3000);

    uint64_t mood_end_timestamp = chrono::duration_cast<chrono::milliseconds>(chrono::system_clock::now().time_since_epoch()).count() + distrib(gen) + 60000;

    uint64_t last_pet_time = 0;

    uint64_t last_pet_left = 0;
    uint64_t last_pet_right = 0;

    uint16_t last_pet_gen = 0;

    while (ret && ydlidar::os_isOk())
    {
        // check if entered remote state
        
        char kbval = getch();
        while(getch() >= 'a');
        if(robot_mood == mood_remote)
        {
            gpioWrite(RIGHT_ENABLE, 0);
            gpioWrite(LEFT_ENABLE, 0);
            if(kbval == 'h')
            {
                robot_mood = mood_happy;
                uint64_t mood_end_timestamp = chrono::duration_cast<chrono::milliseconds>(chrono::system_clock::now().time_since_epoch()).count() + distrib(gen) + 60000;
                if(!laser_on_state)
                {
                    laser.turnOn();
                    laser_on_state = true;
                }
            }
            if(kbval == 'w')
            {
                gpioWrite(RIGHT_UPPER, 1);
                gpioWrite(RIGHT_LOWER, 0);
                gpioWrite(LEFT_UPPER, 1);
                gpioWrite(LEFT_LOWER, 0);
                gpioWrite(RIGHT_ENABLE, 1);
                gpioWrite(LEFT_ENABLE, 1);
            }
            if(kbval == 'a')
            {
                gpioWrite(RIGHT_UPPER, 1);
                gpioWrite(RIGHT_LOWER, 0);
                gpioWrite(LEFT_UPPER, 0);
                gpioWrite(LEFT_LOWER, 1);
                gpioWrite(RIGHT_ENABLE, 1);
                gpioWrite(LEFT_ENABLE, 1);
            }
            if(kbval == 's')
            {
                gpioWrite(RIGHT_UPPER, 0);
                gpioWrite(RIGHT_LOWER, 1);
                gpioWrite(LEFT_UPPER, 0);
                gpioWrite(LEFT_LOWER, 1);
                gpioWrite(RIGHT_ENABLE, 1);
                gpioWrite(LEFT_ENABLE, 1);
            }
            if(kbval == 'd')
            {
                gpioWrite(RIGHT_UPPER, 0);
                gpioWrite(RIGHT_LOWER, 1);
                gpioWrite(LEFT_UPPER, 1);
                gpioWrite(LEFT_LOWER, 0);
                gpioWrite(RIGHT_ENABLE, 1);
                gpioWrite(LEFT_ENABLE, 1);
            }
            usleep(100000);
        }
        else
        {
            if(kbval == 'k')
            {
                robot_mood = mood_remote;
                if(laser_on_state)
                {
                    laser.turnOff();
                    laser_on_state = false;
                }
            }
        }
        
        uint64_t now = chrono::duration_cast<chrono::milliseconds>(chrono::system_clock::now().time_since_epoch()).count();
        // Do checks on the touch sensors
        int right_in = gpioRead(TOUCH_RIGHT);
        bool is_pet_right = ((now - last_right_change) < 1000);
        if(right_in == 1 && last_right_touch == 0)
        {
            last_right_change = now;
        }
        last_right_touch = right_in;
        int left_in = gpioRead(TOUCH_LEFT);
        bool is_pet_left = ((now - last_left_change) < 1000);
        if(left_in == 1 && last_left_touch == 0)
        {
            last_left_change = now;
        }
        last_left_touch = left_in;

        cout << "current mood: " << robot_mood << ", " << mood_end_timestamp - now << "\r" << endl;

        // mood handler
        switch(robot_mood)
        {
            case mood_happy:
            case mood_hide:
            case mood_upset:
            {
                LaserScan scan;
                if (!laser.doProcessSimple(scan))
                {
                    continue;
                }
                robot_mood = handle_laser_moods(scan, robot_mood);
                if(robot_mood == mood_freeze)
                {
                    // Set timer for freeze/pet mood
                    mood_end_timestamp = now + 20000;
                    // turn off laser
                    if(laser_on_state)
                    {
                        laser.turnOff();
                        laser_on_state = false;
                    }
                }
                else if(robot_mood == mood_pet)
                {
                    // Set timer for freeze/pet mood
                    mood_end_timestamp = now + 60000 + distrib(gen);
                    last_pet_time = now;
                    last_pet_right = last_pet_time;
                    last_pet_left = last_pet_time;
                    // turn off laser
                    if(laser_on_state)
                    {
                        laser.turnOff();
                        laser_on_state = false;
                    }
                }
                else if(is_pet_right || is_pet_left)
                {
                    if(robot_mood == mood_hide)
                    {
                        robot_mood = mood_upset;
                        mood_end_timestamp = now + 60000 + distrib(gen);
                    }
                    else if(robot_mood == mood_happy)
                    {
                        robot_mood = mood_pet;
                        mood_end_timestamp = now + 60000 + distrib(gen);
                        last_pet_time = now;
                        last_pet_right = last_pet_time;
                        last_pet_left = last_pet_time;
                        // turn off laser
                        if(laser_on_state)
                        {
                            laser.turnOff();
                            laser_on_state = false;
                        }
                    }
                }
                else if(now > mood_end_timestamp)
                {
                    if(mood_happy)
                    {
                        robot_mood = mood_hide;
                        mood_end_timestamp = now + 120000 + distrib(gen);
                    }
                    else if(mood_hide || mood_upset)
                    {
                        robot_mood = mood_happy;
                        mood_end_timestamp = now + 180000 + distrib(gen);
                    }
                }
                break;
            }
            case mood_freeze:
            {
                if(is_pet_left || is_pet_right)
                {
                    robot_mood = mood_pet;
                    mood_end_timestamp = now + 60000 + distrib(gen);
                    last_pet_time = now;
                    last_pet_right = last_pet_time;
                    last_pet_left = last_pet_time;
                }
                else if(now > mood_end_timestamp)
                {
                    robot_mood = mood_hide;
                    mood_end_timestamp = now + 20000;
                    // turn on laser
                    if(!laser_on_state)
                    {
                        laser.turnOn();
                        laser_on_state = true;
                    }
                }
                break;
            }
            case mood_pet:
            {
                // occasionally twitch motors
                // If has not been pet in some time, switch to happy
                // set motors to move forward
                gpioWrite(RIGHT_UPPER, 1);
                gpioWrite(RIGHT_LOWER, 0);
                gpioWrite(LEFT_UPPER, 1);
                gpioWrite(LEFT_LOWER, 0);
                if(is_pet_right)
                {
                    last_pet_time = now;
                    last_pet_right = last_pet_time;
                }
                if(is_pet_left)
                {
                    last_pet_time = now;
                    last_pet_left = last_pet_time;
                }
                if(now - last_pet_right > 2200 + last_pet_gen)
                {
                    gpioWrite(RIGHT_ENABLE, 0);
                    last_pet_right = now;
                    last_pet_gen = twitch(gen);
                }
                else if(now - last_pet_right > 2000 + last_pet_gen)
                {
                    gpioWrite(RIGHT_ENABLE, 1);
                }
                if(now - last_pet_left > 2200 + last_pet_gen)
                {
                    gpioWrite(LEFT_ENABLE, 0);
                    last_pet_left = now;
                    last_pet_gen = twitch(gen);
                }
                else if(now - last_pet_left > 2000 + last_pet_gen)
                {
                    gpioWrite(LEFT_ENABLE, 1);
                }
                if(now - last_pet_time > 20000)
                {
                    robot_mood = mood_upset;
                    mood_end_timestamp = now + 20000;
                    // turn on laser
                    if(!laser_on_state)
                    {
                        laser.turnOn();
                        laser_on_state = true;
                    }
                }
                if(now > mood_end_timestamp)
                {
                    robot_mood = mood_upset;
                    mood_end_timestamp = now + 60000 + distrib(gen);
                    // turn on laser
                    if(!laser_on_state)
                    {
                        laser.turnOn();
                        laser_on_state = true;
                    }
                }
                break;
            }
            default:
            {
                break;
            }
        }
    }

    // Stop the device scanning thread and disable motor.
    if(laser_on_state)
    {
        laser.turnOff();
        laser_on_state = false;
    }
    // Uninitialize the SDK and Disconnect the LiDAR.
    laser.disconnecting();

    gpioWrite(RIGHT_ENABLE, 0);
    gpioWrite(LEFT_ENABLE, 0);

    gpioWrite(RIGHT_UPPER, 0);
    gpioWrite(RIGHT_LOWER, 0);
    gpioWrite(LEFT_UPPER, 0);
    gpioWrite(LEFT_LOWER, 0);

    gpioTerminate();

    endwin();
    return 0;
}
