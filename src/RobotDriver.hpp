#pragma once

#include "Drivers/IMotor.hpp"

namespace kait {

class RobotDriver {
public:
    RobotDriver();
    MotorController& getLeftMotor();
    MotorController& getRightMotor();
private:
    MotorController leftMotor_;
    MotorController rightMotor_;
    spikeapi::Motor leftMotorDevice_;
    spikeapi::Motor rightMotorDevice_;
};

}
