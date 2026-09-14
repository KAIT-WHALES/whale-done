/* 偽の pup_ultrasonic_sensor（C の API）。中身は tools/sim/World.cpp。 */
#pragma once
#include <stdint.h>

typedef int pbio_port_id_t;
typedef struct pup_device_t pup_device_t;

pup_device_t* pup_ultrasonic_sensor_get_device(pbio_port_id_t port);
