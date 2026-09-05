#include "../Context.hpp"
#include "IDriving.hpp"

namespace kait {

class PidController {
public:
    PidController(double kp, double ki, double kd) 
        : kp_(kp), ki_(ki), kd_(kd),
          integral_(0.0),
          prevError_(0.0) {}

    double compute(double error, double dt) {
        integral_ += error * dt;
        double derivative = (error - prevError_) / dt;
        prevError_ = error;
        return kp_ * error + ki_ * integral_ + kd_ * derivative;
    }
private:
    double kp_;
    double ki_;
    double kd_;
    double integral_;
    double prevError_;
};

class LineTrace : public IDriving {
public:
    LineTrace() : pidController_(0.7, 0.0, 0.0) {}
    void inspection(RobotContext& ctx) override;
    void run(RobotContext& ctx) override;
private:
    int baseSpeed_ {40};
    PidController pidController_;
};

}
