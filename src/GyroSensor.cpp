#include "IMU.hpp"

namespace spikeapi {

IMU::IMU(void) {
  // このinitは2回目以降エラーとなるが、値を取る上では問題ないためそのままとする
  hub_imu_init();
}
float IMU::getTemperature() const { 
  return hub_imu_get_temperature(); 
}

bool IMU::isReady() const {
  return hub_imu_is_ready();
}

bool IMU::isStationary()const{
    return hub_imu_is_stationary();
}

void IMU::setTilt(float angle){
    hub_imu_set_tilt(angle);
}

float IMU::getHeading() const{
    return hub_imu_get_heading();
}

void IMU::resetHeading(){
    hub_imu_reset_heading();
}
bool IMU::hasError() {
     return false; 
}

} //namespace spikeapi
