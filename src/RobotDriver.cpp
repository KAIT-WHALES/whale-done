#include "RobotDriver.hpp"
#include <kernel.h>

namespace kait {

using namespace spikeapi;

RobotDriver::RobotDriver() 
    : rightMotorDevice_(EPort::PORT_A),
      leftMotorDevice_(EPort::PORT_B, Motor::EDirection::COUNTERCLOCKWISE),
      rightMotor_(rightMotorDevice_),
      leftMotor_(leftMotorDevice_),
      display_() { }

MotorController& RobotDriver::getLeftMotor() { return leftMotor_; }
MotorController& RobotDriver::getRightMotor() { return rightMotor_; }
HubDisplay& RobotDriver::getDisplay() { return display_; }
void RobotDriver::sleepMSec(uint32_t msec) { dly_tsk(msec * 1000); }

}

