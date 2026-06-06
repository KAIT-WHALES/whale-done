#pragma once

#include "Drivers/IMotor.hpp"
#include "Drivers/HubDisplay.hpp"

#include <stdio.h>
#include "syssvc/serial.h"
#include "serial/serial.h"
#include "serial/newlib.h"

namespace kait {

class RobotDriver {
public:
    RobotDriver();
    MotorController& getLeftMotor();
    MotorController& getRightMotor();
    HubDisplay& getDisplay();
    void sleepMSec(uint32_t msec);
    bool establishBTConnection();
    FILE* getBTFilePointer() { return fp; }
private:
    spikeapi::Motor rightMotorDevice_;
    spikeapi::Motor leftMotorDevice_;
    MotorController rightMotor_;
    MotorController leftMotor_;
    HubDisplay display_;
    FILE *fp; // Bluetooth通信のためのファイルポインタ
};

}
