#include "ArmMotor.hpp"

namespace kait {

ArmMotor::ArmMotor(EPort port)
    : motor_(port, spikeapi::Motor::EDirection::COUNTERCLOCKWISE) {}

bool ArmMotor::isConnected() {
    return !motor_.hasError();
}

void ArmMotor::setPower(int power) {
    if (!isConnected()) {
        return;
    }
    motor_.setPower(power);
}

int32_t ArmMotor::getAngle() {
    if (!isConnected()) {
        return 0;
    }
    return motor_.getCount();
}

void ArmMotor::hold() {
    if (!isConnected()) {
        return;
    }
    motor_.hold();
}

void ArmMotor::resetAngle() {
    if (!isConnected()) {
        return;
    }
    motor_.resetCount();
}

}  // namespace kait
