/* 偽の pbio/iodev.h。距離センサの TRAW（往復時間 [マイクロ秒]）だけ返す。 */
#pragma once
#include <stdint.h>
#include <pbio/error.h>
#include <spike/pup/ultrasonicsensor.h>

#define PBIO_IODEV_MODE_PUP_ULTRASONIC_SENSOR__TRAW 5

pbio_error_t pup_device_get_values(pup_device_t* device, uint8_t mode, int32_t* values);
