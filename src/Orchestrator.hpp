#pragma once

#include "RobotDriver.hpp"
#include "Calibrator.hpp"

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
