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

namespace kait {

class Orchestrator {
public:
  Orchestrator();

  void prepare();
  void run();
  bool isFinished();
private:
  int targetBrightness = 0;
  bool isLeftCourse = true;
  spikeapi::IMU gyroSensor_;
  // MotorController motor_;
  spikeapi::ColorSensor colorSensor_;
  spikeapi::Display hubDisplay_;
  spikeapi::Button hubButton_;
  spikeapi::Clock clock_;
  FILE* fp_;
};

}

