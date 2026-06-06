#include "Calibrator.hpp"

namespace kait {

Calibrator::Calibrator(RobotDriver& driver)
    : driver_(driver) {}

void Calibrator::start() {
    // C means "Calibration"
    driver_.getDisplay().displayChar('C');

    FILE *fp = driver_.getBTFilePointer();

    // send this msg to Pybricks.com
    fprintf(fp, "Hello from Calibrator!\n");
    // ここからキャリブレーションのコードを書く
}

}
