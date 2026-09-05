#include "GyroSensor.hpp"

namespace kait {

GyroSensor::GyroSensor() : imu_() {
    while (!imu_.isReady()) { }
}

void GyroSensor::getAcceleration(Acceleration& acc) {
    // not impl yet
}

void GyroSensor::getAngularVelocity(AngularVelocity& ang) {
    // not impl yet
}

bool GyroSensor::isStationary() const {
    // not impl yet
    return false;
}

void GyroSensor::setTilt(float angle) {
    // not impl yet
}

float GyroSensor::getHeading() const {
    // not impl yet
    return 30.0f;
}

void GyroSensor::resetHeading() {
    // not impl yet
}

}
