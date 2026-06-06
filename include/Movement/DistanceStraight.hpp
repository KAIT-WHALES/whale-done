#pragma once

#include "RobotDriver.hpp"

namespace kait {

class DistanceStraight {
public:
    DistanceStraight(RobotDriver &robotDriver);
    void setup(int distance);
    void run();
    bool isFinished();
private:
    RobotDriver &robotDriver_;
    enum State {
        RUNNING,
        COMPLETED
    };
    State state_;
    float targetrotate_; 
    const float M_PI = 3.14159265358979323846f;
    const float Wheel_Diameter = 55.6f; // 車輪の直径(mm)
};

}
