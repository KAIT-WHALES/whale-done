// 偽の spikeapi::IMU。向きは World.cpp の走行体の向き（左まわりで増える、度）をそのまま返す。
#pragma once
#include "../../sim_api.h"

extern "C++" {
namespace spikeapi {

class IMU {
 public:
  struct Acceleration { float x, y, z; };
  struct AngularVelocity { float x, y, z; };

  void getAcceleration(Acceleration& a) const { a = Acceleration{0, 0, 9.8f}; }
  void getAngularVelocity(AngularVelocity& w) const { w = AngularVelocity{0, 0, 0}; }
  bool isReady() const { return true; }
  bool isStationary() const { return true; }
  void setTilt(float) {}
  float getHeading() const { return sim::headingDeg(); }
  void resetHeading() {}
};

}  // namespace spikeapi
}
