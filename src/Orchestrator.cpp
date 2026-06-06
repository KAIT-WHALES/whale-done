#include "Orchestrator.hpp"

namespace kait {

Orchestrator::Orchestrator() { }

void Orchestrator::start() {
    Calibrator calibrator(robotDriver);
    ds = std::make_unique<DistanceStraight>(robotDriver);
    ds->setup(100);
    // calibrator.start();
    while(!robotDriver.establishBTConnection()){
        robotDriver.getDisplay().displayChar('X');
    }
    robotDriver.getDisplay().displayChar('O');
}

// サブタスクでずっと呼び出される関数
void Orchestrator::update() {
    if (ds && !ds->isFinished()) { ds->run(); }
}
// 今のところは常にfalseを返す
bool Orchestrator::finished() {
    return ds ? ds->isFinished() : true;
}

}
