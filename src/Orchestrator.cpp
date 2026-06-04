#include "Orchestrator.hpp"

namespace kait {

Orchestrator::Orchestrator() { }

void Orchestrator::start() {
    RobotDriver robotDriver;
    Calibrator calibrator(robotDriver);

    calibrator.start();
}

// サブタスクでずっと呼び出される関数
void Orchestrator::update() { }

// 今のところは常にfalseを返す
bool Orchestrator::finished() {
    return false;
}

}
