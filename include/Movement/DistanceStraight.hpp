#pragma once

#include "RobotDriver.hpp"
#undef alignof
#include <cmath>

namespace kait {

class DistanceStraight {
public:
    DistanceStraight(RobotDriver &robotDriver);
    void setup(double distance);
    void run();
    bool isFinished();
private:
    RobotDriver &robotDriver_;
    enum State {
        RUNNING,
        COMPLETED
    };
    State state_;
    double targetrotate_; 
    const double Wheel_Diameter = 55.6; // 車輪の直径(mm)
};

}
