#include "GyroSensor.hpp"

namespace kait {

GyroSensor::GyroSensor(void) {
  // 初期化は spikeapi::IMU のコンストラクタ（hub_imu_init()）が行う
}

void GyroSensor::getAcceleration(Acceleration& accel) {
  gyrosensor_.getAcceleration(accel);
}

void GyroSensor::getAngularVelocity(AngularVelocity& ang) {
  gyrosensor_.getAngularVelocity(ang);
}


bool GyroSensor::isReady() const {
  return gyrosensor_.isReady();
}

bool GyroSensor::isStationary()const{
    return gyrosensor_.isStationary();
}

void GyroSensor::setTilt(float angle){
    return gyrosensor_.setTilt(angle);
}

float GyroSensor::getHeading()const{
    return gyrosensor_.getHeading();
}

void GyroSensor::resetHeading(){
    return gyrosensor_.resetHeading();
}
} //namespace kait
