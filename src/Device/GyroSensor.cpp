#include "GyroSensor.hpp"

namespace kait {

GyroSensor::GyroSensor(void) {
  // このinitは2回目以降エラーとなるが、値を取る上では問題ないためそのままとする
  hub_gyrosensor_init();
}

void GyroSensor::getAcceleration(Acceleration &accel);
{
  accel.x=hub_gyrosensor_get_acceleration_x();
  accel.y=hub_gyrosensor_get_acceleration_y();
  accel.z=hub_gyrosensor_get_acceleration_z();
}

void GyroSensor::getAngularVelocity(AngularVelocity &ang);
{
  ang.x=hub_gyrosensor_get_angularvelocity_x();
  ang.y=hub_gyrosensor_get_angularvelocity_y();
  ang.z=hub_gyrosensor_get_angularvelocity_z();
}


bool GyroSensor::isReady() const {
  return hub_gyrosensor_is_ready();
}

bool GyroSensor::isStationary()const{
    return hub_gyrosensor_is_stationary();
}

void GyroSensor::setTilt(float angle){
    hub_gyrosensor_set_tilt(angle);
}

float GyroSensor::getHeading() const{
    return hub_gyrosensor_get_heading();
}

void GyroSensor::resetHeading(){
    hub_gyrosensor_reset_heading();
}
bool GyroSensor::hasError() {
     return false; 
}

} //namespace spikeapi
