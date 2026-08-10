#include "GyroSensor.hpp"

namespace kait {

GyroSensor::GyroSensor(void) {
  // このinitは2回目以降エラーとなるが、値を取る上では問題ないためそのままとする
  hub_gyrosensor_init();
}

void GyroSensor::getAcceleration(spikeapi::IMU Acceleration& accel)const{
  gyrosensor_.getAcceleration(accel);
}

void GyroSensor::getAngularVelocity(spikeapi::IMU AngularVelocity& ang)const{
  gyrosensor_.getAngularVelocity(ang);
}


bool GyroSensor::isReady() const {
  return gyrosensor.isReady();
}

bool GyroSensor::isStationary()const{
    return gyrosensor.isStationary();
}

void GyroSensor::setTilt(float angle){
    return gyrosensor.setTilt(angle);
}

float GyroSensor::getHeading()const{
    return gyrosensor.getHeading();
}

void GyroSensor::resetHeading(){
    return gyrosensor.resetHeading();
}
} //namespace spikeapi
