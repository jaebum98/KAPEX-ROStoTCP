#include <rclcpp/rclcpp.hpp> 
#include <std_msgs/msg/string.hpp>
#include <vector>
#include <map>
#include "tcpsocket.hpp"
#include <iostream>
// #include "task.hpp"
#include <bitset>
#include <cmath>

#include <jsoncpp/json/json.h>
#include <jsoncpp/json/writer.h>

using namespace std;

class robotStatus {
    
public:
    robotStatus();
    int setRobotName(string name);
    int setRobotID(string ID);
    int setIP(string ip);    

    int setPosition(float x, float y, float z) {
        posx = x*1000;
        posy = y*1000;
        posz = z*1000;
        return 0;
    }
    int setOrientation(float o) {
        orientation = o*1000;
        return 0;
    }
    int setNavStatus(string NavStatus){
        navstatus = NavStatus;
        return 0;
    }

    int writeRobotStatus(Json::Value &nStatus);

    int writeRobotinitdata(Json::Value &InitData);

private:
    string robotName;       // name of this robot
    string robotID;         // id of this robot
    string IP_address;      // network IP address

    int posx=-1;             // x-position (for later use)
    int posy=-1;             // y-position (for later use)
    int posz=-1;  
    int orientation=-1; 
    string navstatus="None";
};

