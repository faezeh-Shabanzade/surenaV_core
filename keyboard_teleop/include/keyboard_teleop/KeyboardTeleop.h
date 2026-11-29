# pragma once

#include <ros/ros.h>
#include <std_msgs/Int32.h>
#include <termios.h>
#include <unistd.h>
#include <iostream>
#include <map>

class KeyboardTeleop{
    // This class has written based on this source:
    // https://github.com/Jayadev22/ubiquitousROS/blob/master/keyboard_pub/src/keyboard.cpp

    public:
        KeyboardTeleop(ros::NodeHandle *nh);
        ~KeyboardTeleop(){}
        void run();
        int getch();

        // Key codes published for terminal escape sequences (arrows, PageUp/Down).
        // Plain characters keep their ASCII codes; these start at 2000 so they
        // can never collide with an ASCII value.
        static const int KEY_UP    = 2000;
        static const int KEY_DOWN  = 2001;
        static const int KEY_RIGHT = 2002;
        static const int KEY_LEFT  = 2003;
        static const int KEY_PGUP  = 2004;
        static const int KEY_PGDN  = 2005;

    private:
        ros::NodeHandle nh;
        ros::Publisher keyboardTeleopPub_;
        // Read one follow-up byte of an escape sequence; -1 if none arrives
        // within timeout_ms (so a lone ESC key press is still reported as 27).
        int readByte(int timeout_ms);
};