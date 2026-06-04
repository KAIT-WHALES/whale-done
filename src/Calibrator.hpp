#include <stdio.h>
#include "syssvc/serial.h"
#include "serial/serial.h"
#include "serial/newlib.h"
#include "RobotDriver.hpp"

namespace kait {

class Calibrator {
public:
    Calibrator(RobotDriver& driver);
    void start();
    bool establishBTConnection();
private:
    RobotDriver& driver_;
};

}
