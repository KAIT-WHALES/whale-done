#include "ArmControl.hpp"
#include <cmath>

namespace kait {

int armPower(double diffDeg, int power, const ArmControlConfig& config) {
    const double limit = std::abs(static_cast<double>(power));

    // 目標から fullPowerDeg 度離れていれば power をそのまま出し、近づくほど弱める
    double command = (limit / config.fullPowerDeg) * diffDeg;
    if (command > limit)  command = limit;
    if (command < -limit) command = -limit;

    // 弱すぎると摩擦と重力に負けて止まるので、向きごとの最低出力まで底上げする
    const double minimum =
        (diffDeg > 0.0) ? static_cast<double>(config.minPowerUp)
                        : static_cast<double>(config.minPowerDown);

    if (command > 0.0) {
        return static_cast<int>(command > minimum ? command : minimum);
    }
    if (command < 0.0) {
        return static_cast<int>(command < -minimum ? command : -minimum);
    }
    return 0;
}

}  // namespace kait
