#include "UltrasonicSensor.hpp"

namespace kait {

UltrasonicSensor::UltrasonicSensor() : ultraSonicSensor_(Port::F) {}

int32_t UltrasonicSensor::getDistance(const) {
    // not impl yet
    return 200;
}

}
