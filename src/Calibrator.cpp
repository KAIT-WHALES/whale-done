#include <thread>
#include <chrono>
#include "Calibrator.hpp"

namespace kait {

Calibrator::Calibrator(RobotDriver& driver)
    : driver_(driver) {}

void Calibrator::start() {
    // C means "Calibration"
    driver_.getDisplay().displayChar('C');

    // Retry until the connection is established
    while (!establishBTConnection()) {  }

    FILE *fp = serial_open_newlib_file(SIO_BLUETOOTH_PORTID);
    if (fp == nullptr) {
        driver_.getDisplay().displayScrollText("Invalid PortId\n", 100);
    }

    // send this msg to Pybricks.com
    fprintf(fp, "Hello from Calibrator!\n");
    // ここからキャリブレーションのコードを書く
}

bool Calibrator::establishBTConnection() {
    ER err = serial_opn_por(SIO_BLUETOOTH_PORTID);
    if (err != E_OK) {
        driver_.getDisplay().displayScrollText("Serial Open Failed\n", 100);
        return false;
    }
    // O means "OK"
    driver_.getDisplay().displayChar('O');
    driver_.sleepMSec(10);
    return true;
}

}
