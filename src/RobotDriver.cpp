#include "RobotDriver.hpp"

namespace kait {

using namespace spikeapi;

RobotDriver::RobotDriver() 
    : rightMotorDevice_(EPort::PORT_A),
      leftMotorDevice_(EPort::PORT_B),
      leftMotor_(leftMotorDevice_),
      rightMotor_(rightMotorDevice_) { }

MotorController& RobotDriver::getLeftMotor() { return leftMotor_; }
MotorController& RobotDriver::getRightMotor() { return rightMotor_; }

}

