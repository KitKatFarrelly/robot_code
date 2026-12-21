Hello!

This was a short weekend project I did using one of my old robots.

It has an hbridge for controlling two dc motors, a ydlidar x4 pro, and two capacitive touch sensors.

Pics are in the repo.

The goal of this project was to make a simple interactive robot for people to interact with.

It is a "pet robot" in some sense.

It has 6 moods, which are controlled by timers and interaction.

1. Happy - this is one of the normal moods. In this mode, it runs around a room, avoiding obstacles in its way. When approached or touched in this mode, it will move to "freeze" or "pet" mood.
2. Hide - this is one of the normal moods. In this mode, it will try to find a space to hide in. The robot will not respond to touch or approach in this mode.
3. Upset - this mode is entered upon exiting "pet" mode due to the timer running out. This mode is similar to happy except it will not respond to touch.
4. Freeze - this mode is entered when the robot is approached very closely. It will stop moving, and wait for touch to enter "pet" mode.
5. Pet - this mode allows the user to pet the robot. the side which is not being pet will occasionally twitch that wheel.
6. Remote - this mode allows the robot operator to control the robot remotely. This is important for making sure the robot does not fall down stairs or get stuck on wires or other low obstacles.

This project took around 16 hours to complete. In addition to the programming, I also designed a battery pack holder which was 3d printed. The Freecad project and STL files are also in this repo.

It turns out that the raspberry pi is actually quite a good platform for testing sensors and robotic algorithms, so expect to see more of this robot in the future. My next project with it will probably involve ToF cameras, an IMU, and a SLAM algorithm.

To build:
1. Install the YDLidar SDK as directed in their repo.
2. create a build directory in this directory
3. run cmake ..
4. run make

To run:
5. run ./robot_code
