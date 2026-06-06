#include "Movement/DistanceStraight.hpp"

namespace kait {

DistanceStraight::DistanceStraight(RobotDriver &robotDriver)
    : robotDriver_(robotDriver), state_(RUNNING), targetrotate_(0.0f) { }


void DistanceStraight::setup(int distance) {
    robotDriver_.getLeftMotor().resetCount();
    robotDriver_.getRightMotor().resetCount();
    // 距離から目標回転角を計算[°]
    targetrotate_ = (static_cast<double>(distance) / (Wheel_Diameter * M_PI) * 360.0);
}

void DistanceStraight::run() {
    FILE *fp = robotDriver_.getBTFilePointer();
    fprintf(fp, "こんな風に書く。ここは消して");
    switch(state_) {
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

bool DistanceStraight::isFinished() {
    return  state_ == COMPLETED;
}

}
