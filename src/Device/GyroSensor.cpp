#include "GyroSensor.hpp"

namespace kait {

  GyroSensor::GyroSensor() : imu_() {
    setTilt(51.0f);
  }

  float GyroSensor::getHeading() const {
    constexpr float kDegToRad = 3.14159265358979f / 180.0f;
    return imu_.getHeading() * kDegToRad;
  }

  void GyroSensor::resetHeading() {
    imu_.resetHeading();
  }

  void GyroSensor::setTilt(float angle) {
    imu_.setTilt(angle);
  }

  bool GyroSensor::isStationary() const {
    return imu_.isStationary();
  }

} //namespace kait
