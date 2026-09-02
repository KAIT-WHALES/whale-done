#include "ArmMotor.hpp"

namespace kait {

ArmMotor::ArmMotor(EPort port) : motor_(port) {}

void ArmMotor::setPower(int power) {
    motor_.setPower(power);
}

int32_t ArmMotor::getAngle() {
    return motor_.getCount();
}

void ArmMotor::hold() {
    motor_.hold();
}

void ArmMotor::resetAngle() {
    motor_.resetCount();
}

}  // namespace kait
