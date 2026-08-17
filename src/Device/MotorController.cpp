// setPower(right_pwm, left_pwm);
// のように左右のパワーを設定できるようにする
#include "MotorController.hpp"

namespace kait {

MotorController::MotorController() 
    : rightMotor(EPort::PORT_A),
    leftMotor(EPort::PORT_B, spikeapi::Motor::EDirection::COUNTERCLOCKWISE)
{ }

void MotorController::setPower(int rightPower, int leftPower) {
    rightMotor.setPower(rightPower);
    leftMotor.setPower(leftPower);
}

int32_t MotorController::getRightEncoder() {
    return rightMotor.getCount();
}

int32_t MotorController::getLeftEncoder() {
    return leftMotor.getCount();
}


}

