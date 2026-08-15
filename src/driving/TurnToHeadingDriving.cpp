#include "TurnToHeadingDriving.hpp"
#include "../Calculation/utility.hpp"
#include <cmath>

namespace kait {

namespace {
constexpr double kPi = 3.14159265358979;
constexpr double kCoastRad = 0.12;        // 判定許容より少し狭い範囲で停止する
constexpr double kSingularityRad = 0.25;  // ±π付近では旋回方向を固定する
constexpr double kKpRad = 0.7;            // この誤差で最大パワーになる
constexpr double kKd = 8.0;               // 角速度に対する制動
}  // namespace

TurnToHeadingDriving::TurnToHeadingDriving(double targetHeadingRad, int turnPower)
    : targetHeadingRad_(targetHeadingRad),
      turnPower_(turnPower),
      turnSign_(0),
      prevHeading_(0.0),
      havePrevHeading_(false) {}

void TurnToHeadingDriving::resetTurnState() {
    turnSign_ = 0;
    havePrevHeading_ = false;
}

void TurnToHeadingDriving::inspection(RobotContext& ctx) {
    (void)ctx;
    resetTurnState();
}

void TurnToHeadingDriving::run(RobotContext& ctx) {
    double current = ctx.odometry.getPosition().heading;
    double diff = utility::normalizeAngle(targetHeadingRad_ - current);
    double mag = std::abs(diff);

    double rate = 0.0;
    if (havePrevHeading_) {
        double dt = (ctx.deltaSec > 1e-6) ? ctx.deltaSec : 0.008;
        rate = utility::normalizeAngle(current - prevHeading_) / dt;
    }
    prevHeading_ = current;
    havePrevHeading_ = true;

    if (mag <= kCoastRad) {
        ctx.device.motor.setPower(0, 0);
        return;
    }

    int sign = (diff >= 0.0) ? 1 : -1;
    if (mag > kPi - kSingularityRad && turnSign_ != 0) {
        sign = turnSign_;
    } else if (turnSign_ != 0 && sign != turnSign_) {
        // 目標を通り過ぎた。逆旋回するとハンチングするので止める。
        ctx.device.motor.setPower(0, 0);
        return;
    }
    turnSign_ = sign;

    double kp = static_cast<double>(turnPower_) / kKpRad;
    double cmd = kp * diff - kKd * rate;
    if (cmd > turnPower_) {
        cmd = turnPower_;
    } else if (cmd < -turnPower_) {
        cmd = -turnPower_;
    }

    // ±π固定中は PD の符号より固定方向を優先する
    if (sign * cmd < 0.0) {
        cmd = sign * std::abs(cmd);
    }

    int power = static_cast<int>(cmd);
    if (power == 0) {
        power = sign;
    }
    ctx.device.motor.setPower(power, -power);
}

void TurnToHeadingDriving::setTargetHeading(double targetHeadingRad) {
    targetHeadingRad_ = targetHeadingRad;
    resetTurnState();
}

}  // namespace kait
