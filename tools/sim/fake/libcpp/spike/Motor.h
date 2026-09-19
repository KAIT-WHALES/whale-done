// 偽の spikeapi::Motor。回る向きの設定（EDirection）は実機で合わせてある前提で、
// ここでは「正のパワーで前（アームは上）へ回り、そのときカウントが増える」とする。
#pragma once
#include "../../sim_api.h"

extern "C++" {
namespace spikeapi {

class Motor {
 public:
  enum class EDirection { CLOCKWISE, COUNTERCLOCKWISE };

  explicit Motor(EPort port, EDirection = EDirection::CLOCKWISE, bool resetCount = true) : port_(port) {
    if (resetCount) sim::resetMotorCount(port_);
  }
  void setPower(int power) { sim::setMotorPower(port_, power); }
  void hold() { sim::holdMotor(port_); }
  void stop() { sim::setMotorPower(port_, 0); }
  void brake() { sim::setMotorPower(port_, 0); }
  int32_t getCount() const { return sim::motorCount(port_); }
  void resetCount() { sim::resetMotorCount(port_); }

 private:
  EPort port_;
};

}  // namespace spikeapi
}
