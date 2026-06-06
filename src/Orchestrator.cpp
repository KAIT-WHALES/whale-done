#include "Orchestrator.hpp"

namespace kait {
namespace  {
RobotDriver g_robotDriver;
DistanceStraight ds(g_robotDriver);
}
Orchestrator::Orchestrator() { }

void Orchestrator::start() {
    Calibrator calibrator(g_robotDriver);
    ds.setup(100);
    calibrator.start();

}

// サブタスクでずっと呼び出される関数
void Orchestrator::update() {
    if(ds.isFinished())ds.run();
 
}
// 今のところは常にfalseを返す
bool Orchestrator::finished() {
    return false;
}

}
