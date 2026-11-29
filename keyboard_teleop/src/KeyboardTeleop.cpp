#include "KeyboardTeleop.h"

#include <sys/select.h>

KeyboardTeleop::KeyboardTeleop(ros::NodeHandle *nh){
    keyboardTeleopPub_ = nh->advertise<std_msgs::Int32>("/keyboard_command", 50);
}

int KeyboardTeleop::getch(){
    static struct termios oldt, newt;
    tcgetattr( STDIN_FILENO, &oldt);           // save old settings
    newt = oldt;
    newt.c_lflag &= ~(ICANON | ECHO);                 // disable buffering
    tcsetattr( STDIN_FILENO, TCSANOW, &newt);  // apply new setting
    int ch = getchar();                        // read character (non-blocking
    tcsetattr( STDIN_FILENO, TCSANOW, &oldt);  // restore old settings
    return ch;
}

int KeyboardTeleop::readByte(int timeout_ms){
    fd_set set;
    FD_ZERO(&set);
    FD_SET(STDIN_FILENO, &set);
    struct timeval tv;
    tv.tv_sec  = timeout_ms / 1000;
    tv.tv_usec = (timeout_ms % 1000) * 1000;
    if (select(STDIN_FILENO + 1, &set, NULL, NULL, &tv) != 1) return -1;
    return getchar();
}

void KeyboardTeleop::run(){
    int data = 0;
    while (ros::ok() && data != 'q')
    {
        std_msgs::Int32 c;
        data = this->getch(); // call your non-blocking input function

        // Decode terminal escape sequences for the arrow keys and PageUp/PageDown
        // (e.g. the up arrow arrives as ESC [ A). They are published as distinct
        // codes >= 2000 so subscribers can tell them apart from ASCII keys.
        if (data == 27) {
            int b1 = readByte(50);
            if (b1 == '[' || b1 == 'O') {
                int b2 = readByte(50);
                int seq = -1;
                switch (b2) {
                    case 'A': seq = KEY_UP;    break;
                    case 'B': seq = KEY_DOWN;  break;
                    case 'C': seq = KEY_RIGHT; break;
                    case 'D': seq = KEY_LEFT;  break;
                    case '5': if (readByte(50) == '~') seq = KEY_PGUP; break;
                    case '6': if (readByte(50) == '~') seq = KEY_PGDN; break;
                    default: break;
                }
                if (seq > 0) {
                    c.data = seq;
                    keyboardTeleopPub_.publish(c);
                    ros::spinOnce();
                    continue;
                }
            }
            // Lone ESC press (or an unknown sequence): still publish 27 so
            // consumers can use ESC as a stop/exit key.
            c.data = 27;
            keyboardTeleopPub_.publish(c);
            ros::spinOnce();
            continue;
        }

        c.data = data;
        keyboardTeleopPub_.publish(c);
        ros::spinOnce();
    }
}

int main(int argc, char** argv){
    ros::init(argc, argv, "keyboard_teleop");
    ros::NodeHandle nh;
    KeyboardTeleop key(&nh);
    key.run();
    return 0;
}