#include "UltrasonicSensor.hpp"

namespace kait {

UltrasonicSensor::UltrasonicSensor() : ultraSonicSensor_(Port::F) {}

int32_t UltrasonicSensor::getDistance() {
    // not impl yet
    return 200;
}

}
