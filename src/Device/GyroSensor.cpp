#include "GyroSensor.hpp"

namespace kait {

GyroSensor::GyroSensor(void) {
  // このinitは2回目以降エラーとなるが、値を取る上では問題ないためそのままとする
  hub_gyrosensor_init();
}

void GyroSensor::getAcceleration(Acceleration& accel)const{
  gyrosensor_.getAcceleration(accel);
}

void GyroSensor::getAngularVelocity(AngularVelocity& ang)const{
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
} //namespace spikeapi
