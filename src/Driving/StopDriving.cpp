#include "StopDriving.hpp"

namespace kait {

void StopDriving::inspection(RobotContext& ctx) {
    // 停止に事前準備は不要
}

void StopDriving::run(RobotContext& ctx) {
    // 規約5.11の「完全停止」は全モータが停止／保持していればよい。
    // ここでは左右モータのパワーを0にして停止を維持する。
    ctx.device.motor.setPower(0, 0);
}

}  // namespace kait
