#include "BottleCatchJudgement.hpp"

namespace kait {

BottleCatchJudgement::BottleCatchJudgement(double catchDistanceMm)
    : catchDistanceMm_(catchDistanceMm), mode_(Mode::Undecided) {}

bool BottleCatchJudgement::judge(RobotContext& ctx) {
    auto& sensor = ctx.device.ultrasonicSensor;

    if (mode_ == Mode::Undecided) {
        // 最初の1回だけDISTLを試す。有効値ならこの区間はDISTLに統一し、
        // 無効ならTRAWに統一する（このtick内で切り替わり、50ms待つのは一度だけ）。
        const int32_t distl = sensor.getDistance();
        if (distl > 0) {
            mode_ = Mode::Distl;
            return distl <= catchDistanceMm_;
        }
        mode_ = Mode::Traw;
    }

    if (mode_ == Mode::Distl) {
        const int32_t distl = sensor.getDistance();
        return distl > 0 && distl <= catchDistanceMm_;
    }

    const double traw = sensor.getRawDistance();
    return traw >= 0.0 && traw <= catchDistanceMm_;
}

void BottleCatchJudgement::reset() {
    mode_ = Mode::Undecided;
}

void BottleCatchJudgement::setCatchDistance(double catchDistanceMm) {
    catchDistanceMm_ = catchDistanceMm;
}

}  // namespace kait
