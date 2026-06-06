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
