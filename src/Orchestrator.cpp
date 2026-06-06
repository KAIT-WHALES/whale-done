#include "Orchestrator.hpp"

namespace kait {

Orchestrator::Orchestrator() { }

void Orchestrator::start() {
    RobotDriver robotDriver;
    Calibrator calibrator(robotDriver);
    DistanceStraight ds(robotDriver);
    ds.setup(100);
    calibrator.start();
    while(!ds.isFinished()) ds.run();
}

// サブタスクでずっと呼び出される関数
void Orchestrator::update() {
}
// 今のところは常にfalseを返す
bool Orchestrator::finished() {
    return false;
}

}
