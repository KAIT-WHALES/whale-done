#pragma once

#include "Drivers/IMotor.hpp"
#include "Drivers/HubDisplay.hpp"

namespace kait {

class RobotDriver {
public:
    RobotDriver();
    MotorController& getLeftMotor();
    MotorController& getRightMotor();
    HubDisplay& getDisplay();
    void sleepMSec(uint32_t msec);
private:
    spikeapi::Motor rightMotorDevice_;
    spikeapi::Motor leftMotorDevice_;
    MotorController rightMotor_;
    MotorController leftMotor_;
    HubDisplay display_;
};

}
