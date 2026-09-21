// setPower(right_pwm, left_pwm);
// のように左右のパワーを設定できるようにする
#include "MotorController.hpp"

namespace kait {

MotorController::MotorController() 
    : rightMotor(EPort::PORT_A),
    leftMotor(EPort::PORT_B, spikeapi::Motor::EDirection::COUNTERCLOCKWISE),
    ArmMotor(EPort::PORT_C, spikeapi::Motor::EDirection::COUNTERCLOCKWISE)
{ }

void MotorController::setPower(int rightPower, int leftPower) {
    rightMotor.setPower(rightPower);
    leftMotor.setPower(leftPower);
}

void MotorController::setArmPower(int power) {
    ArmMotor.setPower(power);
}

void MotorController::holdArm() {
    ArmMotor.hold();
}

void MotorController::resetArmEncoder() {
    ArmMotor.resetCount();
}

int32_t MotorController::getRightEncoder() {
    return rightMotor.getCount();
}

int32_t MotorController::getLeftEncoder() {
    return leftMotor.getCount();
}

int32_t MotorController::getArmEncoder() {
    return ArmMotor.getCount();
}


}
