
#include "ros_to_tcp/robotStatus.hpp"

using namespace std;

robotStatus::robotStatus()
{

}

int robotStatus::setRobotName(string name)
{
    robotName = name;
    return 0;
}

int robotStatus::setRobotID(string ID)
{
    robotID = ID;
    return 0;
}
int robotStatus::setIP(string ip)
{
    IP_address=ip;
    return 0;
}

int robotStatus::writeRobotStatus(Json::Value &nStatus)
{
    nStatus["lk"] = robotName;
    nStatus["rID"] = robotID;
    
    nStatus["px"] = posx;
    nStatus["py"] = posy;
    nStatus["pz"] = posz;
    nStatus["ori"]  = orientation;
    nStatus["navstatus"] = navstatus;
    return 0;
}

int robotStatus::writeRobotinitdata(Json::Value &InitData)
{
    InitData["lk"] = robotName;
    InitData["rID"] = robotID;
    return 0;

}