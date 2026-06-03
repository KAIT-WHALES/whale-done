#include "Drivers/IMotor.hpp"
#include <algorithm>

namespace kait {

using namespace spikeapi;

MotorController::MotorController(spikeapi::Motor &motor) 
    : motor_(motor) { }

void MotorController::setPower(int power) { motor_.setPower(clampPower(power)); }

int32_t MotorController::getPower() const { return motor_.getPower(); }

int32_t MotorController::getCount() const { return motor_.getCount(); }

void MotorController::resetCount() { motor_.resetCount(); }

void MotorController::stop() { motor_.stop(); }

int MotorController::clampPower(int power) {
    return std::max(-100, std::min(100, power));
}

}
