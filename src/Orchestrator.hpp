#pragma once

#include <libcpp/spike/IMU.h>
#include <libcpp/spike/Motor.h>
#include <libcpp/spike/ColorSensor.h>
#include <libcpp/spike/Display.h>
#include <libcpp/spike/Button.h>
#include <libcpp/spike/Clock.h>

#include <cstdio>
#include <serial/serial.h>
#include <serial/newlib.h>
#include <syssvc/serial.h>

#include "scenario/ScenarioRunner.hpp"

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
