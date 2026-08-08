#pragma once

#ifdef alignof
#undef alignof
#endif

#include "Control/ScenarioRunner.hpp"

namespace kait {

class Orchestrator {
public:
  Orchestrator();

  void prepare(RobotContext& context);
  void update(RobotContext& context);
  bool isFinished();

private:
  ScenarioRunner scenarioRunner_;
};

}
