#include "Movement/DistanceStraight.hpp"

namespace kait {

#define M_PI 3.14159265358979323846

DistanceStraight::DistanceStraight(RobotDriver &robotDriver)
    : robotDriver_(robotDriver), state_(RUNNING), targetrotate_(0.0) { }


void DistanceStraight::setup(double distance) {
    robotDriver_.getLeftMotor().resetCount();
    robotDriver_.getRightMotor().resetCount();
    // 初期状態に戻す
    state_ = RUNNING;
    // 距離から目標回転角を計算[°]
    targetrotate_ = (static_cast<double>(distance) / (Wheel_Diameter * M_PI) * 360.0);
}

void DistanceStraight::run() {
    int32_t leftCount = std::fabs(robotDriver_.getLeftMotor().getCount());
    int32_t rightCount = std::fabs(robotDriver_.getRightMotor().getCount());
    switch(state_) {
        case RUNNING:
            if(rightCount >= targetrotate_ || leftCount >= targetrotate_) {
                // 目標到達 -> 直ちに停止して完了状態へ
                robotDriver_.getLeftMotor().stop();
                robotDriver_.getRightMotor().stop();
                state_ = COMPLETED;
            } else {
                robotDriver_.getLeftMotor().setPower(50);
                robotDriver_.getRightMotor().setPower(50);
            }
            break;
        
        case COMPLETED:
            robotDriver_.getLeftMotor().stop();
            robotDriver_.getRightMotor().stop();
            break;
        
    }
}

bool DistanceStraight::isFinished() {
    return  state_ == COMPLETED;
}

}
