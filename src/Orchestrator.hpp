#pragma once

#ifdef alignof
#undef alignof
#endif

#include "Control/ScenarioRunner.hpp"

#include "scenario/ScenarioRunner.hpp"

namespace kait {

class Orchestrator {
public:
  Orchestrator();

  void prepare(RobotContext& context);
  void setUpScenario(RobotContext& context);
  void update(RobotContext& context);
  bool isFinished();

private:
  ScenarioRunner scenarioRunner_;
  void calibrateBluetooth(RobotContext& context);
  void calibrateCourse(RobotContext& context);
  void calibrateBlackBrightness(RobotContext& context);
  void calibrateWhiteBrightness(RobotContext& context);
};

}
