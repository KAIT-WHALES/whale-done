#pragma once

namespace kait {

class PidController {
public:
    PidController(double kp, double ki, double kd)
        : kp_(kp), ki_(ki), kd_(kd),
          integral_(0.0), prevError_(0.0) {}

    double compute(double error, double dt) {
        integral_ += error * dt;
        double derivative = (error - prevError_) / dt;
        prevError_ = error;
        return kp_ * error + ki_ * integral_ + kd_ * derivative;
    }

    void reset() {
        integral_ = 0.0;
        prevError_ = 0.0;
    }

private:
    double kp_;
    double ki_;
    double kd_;
    double integral_;
    double prevError_;
};

}  // namespace kait
