#include "UltrasonicSensor.hpp"

namespace kait {

UltrasonicSensor::UltrasonicSensor() : ultraSonicSensor_(EPort::PORT_F) {}

int32_t UltrasonicSensor::getDistance() {
    // not impl yet
    return ultraSonicSensor_.getDistance();
}

}
