#include "LineAbortJudgement.hpp"
#include <cmath>

namespace kait {

LineAbortJudgement::LineAbortJudgement(const double& scanStartRotationRad,
                                       double minArmRotationRad,
                                       double maxScanAngleRad,
                                       double lineIgnoreMarginRad)
    : scanStartRotationRad_(scanStartRotationRad),
      minArmRotationRad_(minArmRotationRad),
      maxScanAngleRad_(maxScanAngleRad),
      lineIgnoreMarginRad_(lineIgnoreMarginRad) {}

bool LineAbortJudgement::judge(RobotContext& ctx) {
    const double rotated = std::abs(ctx.odometry.totalRotationRad() - scanStartRotationRad_);

    // 開始直後（まだ右ラインの近く）の誤検知を無視する
    if (rotated < minArmRotationRad_) {
        return false;
    }
    if (!lineJudgement_.judge(ctx)) {
        return false;
    }

    // 最大旋回角付近の黒線検知はチャタリング対策でスルー（最大旋回角到達を優先する）
    const bool nearMaxAngle = rotated >= (maxScanAngleRad_ - lineIgnoreMarginRad_);
    return !nearMaxAngle;
}

}  // namespace kait
