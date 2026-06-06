#pragma once

#include "RobotDriver.hpp"
#include <cmath>
namespace kait {
    class DistanceStraight  {
    public:
        DistanceStraight(RobotDriver &robotDriver);
        void run();
        bool isFinished();
        void setup(int distance);

    private:
        RobotDriver &robotDriver_;
        enum State {
            RUNNING,
            COMPLETED
        } ;
        State state_;
        float targetrotate_; 
        
    };
}