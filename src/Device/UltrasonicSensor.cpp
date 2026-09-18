#include "UltrasonicSensor.hpp"

extern "C" {
#include <pbio/error.h>
#include <pbio/iodev.h>
}

namespace kait {

UltrasonicSensor::UltrasonicSensor()
    : ultraSonicSensor_(EPort::PORT_F),
      device_(pup_ultrasonic_sensor_get_device(
          static_cast<pbio_port_id_t>(EPort::PORT_F))),
      rawPrimed_(false) {}

int32_t UltrasonicSensor::getDistance() {
    return ultraSonicSensor_.getDistance();
}

void UltrasonicSensor::primeRawMode() {
    if (rawPrimed_ || device_ == nullptr) {
        return;
    }
    int32_t ignored = 0;
    // 1回目でモードが TRAW に切り替わる（pbio 内部で 50ms 待つ）
    pup_device_get_values(device_, PBIO_IODEV_MODE_PUP_ULTRASONIC_SENSOR__TRAW, &ignored);
    // 切替直後は前のモードの値が残っているので捨てる
    pup_device_get_values(device_, PBIO_IODEV_MODE_PUP_ULTRASONIC_SENSOR__TRAW, &ignored);
    rawPrimed_ = true;
}

int32_t UltrasonicSensor::getRawMicroseconds() {
    if (device_ == nullptr) {
        return -1;
    }
    primeRawMode();

    int32_t rawUs = 0;
    const pbio_error_t err =
        pup_device_get_values(device_, PBIO_IODEV_MODE_PUP_ULTRASONIC_SENSOR__TRAW, &rawUs);
    if (err != PBIO_SUCCESS) {
        return -1;
    }
    return rawUs;  // エコーなし（32767）もそのまま返す
}

double UltrasonicSensor::getRawDistance() {
    const int32_t rawUs = getRawMicroseconds();
    if (rawUs <= 0 || rawUs > kRawMaxUs) {
        return kInvalidDistance;  // pbioエラー、エコーなし（32767）、範囲外
    }
    return static_cast<double>(rawUs) * kSoundMmPerUs;
}

bool UltrasonicSensor::getRawPresence() {
    return getRawDistance() >= 0.0;  // エコーが取れたかどうかだけを見る（距離は問わない）
}

}  // namespace kait
