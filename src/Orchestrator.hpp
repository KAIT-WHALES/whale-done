#pragma once

#include "RobotDriver.hpp"
#include "Calibrator.hpp"
#include "Movement/DistanceStraight.hpp"
#include <memory>

namespace kait {

class Orchestrator {
public:
  Orchestrator();

  void start();
  void update();
  bool finished();
private:
};

}
