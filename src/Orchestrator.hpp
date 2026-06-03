#pragma once

#include "RobotDriver.hpp"

namespace kait {

class Orchestrator {
public:
  Orchestrator();

  void start();
private:
  bool isInitialized;
};

}
