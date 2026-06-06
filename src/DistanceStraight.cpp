
#include "Movement/DistanceStraight.hpp"

namespace kait {
    DistanceStraight::DistanceStraight(RobotDriver &robotDriver)
        : robotDriver_(robotDriver), state_(RUNNING),targetrotate_(0.0f){}


void setup(int distance) {
        robotDriver_.getLeftMotor().resetCount();
        robotDriver_.getRightMotor().resetCount();
        targetrotate_ = (distance/55.6f * M_PI)*360.0f;
}

    void DistanceStraight::run( ) {
switch(state_) 

        case RUNNING:{
            int32_t leftCount = robotDriver_.getLeftMotor().getCount();
            int32_t rightCount = robotDriver_.getRightMotor().getCount();
            if(rightCount >= targetrotate_ || leftCount >= targetrotate_) {
                state_ = COMPLETED;
            }
            robotDriver_.getLeftMotor().setPower(50);
            robotDriver_.getRightMotor().setPower(50);            
            break;
        }
        case COMPLETED:{
            robotDriver_.getLeftMotor().stop();
            robotDriver_.getRightMotor().stop();
            break;
        }
    }

}
bool isFinished() {
    return  state_ == State::COMPLETED;
}
