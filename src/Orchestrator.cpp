#include "Orchestrator.hpp"

namespace kait {

Orchestrator::Orchestrator()
    : isInitialized(false)
{ }

void Orchestrator::start() {
    if (isInitialized) {
        return;
    }
    RobotDriver robotDriver;
    robotDriver.getLeftMotor().setPower(50);
    robotDriver.getRightMotor().setPower(50);
    isInitialized = true;
}

}
