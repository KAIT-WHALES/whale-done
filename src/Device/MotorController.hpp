#pragma once
#include <libcpp/spike/Motor.h>
#include <cstdint>

namespace kait {

class MotorController {
public:
    MotorController();
    void setPower(int rightPower, int leftPower);
    int32_t getLeftEncoder();
    int32_t getRightEncoder();

private:
    spikeapi::Motor rightMotor;
    spikeapi::Motor leftMotor;
};

}  // namespace kait