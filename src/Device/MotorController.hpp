#pragma once
#include <libcpp/spike/Motor.h>
#include <cstdint>

namespace kait {

class MotorController {
public:
    MotorController();
    void setPower(int rightPower, int leftPower);
    void setArmPower(int power);
    int32_t getLeftEncoder();
    int32_t getRightEncoder();
    int32_t getArmEncoder();

private:
    spikeapi::Motor rightMotor;
    spikeapi::Motor leftMotor;
    spikeapi::Motor ArmMotor;
};

}  // namespace kait
