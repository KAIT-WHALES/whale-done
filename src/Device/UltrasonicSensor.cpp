#include "UltrasonicSensor.hpp"

namespace kait {

UltrasonicSensor::UltrasonicSensor() : ultraSonicSensor_(EPort::PORT_F) {}

int32_t UltrasonicSensor::getDistance() {
    // not impl yet
    // SPIKEAPIを経由するやり方を改める。
    // pup_device_get_values()を使うようにする
    return ultraSonicSensor_.getDistance();
}

}
