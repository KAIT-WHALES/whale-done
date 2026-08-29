#include "ForkScanScene.hpp"
#include <cstdio>

namespace kait {

ForkScanScene::ForkScanScene(const char* label) : label_(label) {}

void ForkScanScene::onEnter(RobotContext& ctx) {
    ctx.debug.activeScene = label_;
    fprintf(ctx.device.fp, "[%s] 走査実行（スタブ）\n", label_);
}

SceneStatus ForkScanScene::tick(RobotContext& ctx) {
    (void)ctx;
    // TODO: 走査本体の実装を追加する
    return SceneStatus::Done;
}

void ForkScanScene::onExit(RobotContext& ctx) {
    ctx.device.motor.setPower(0, 0);
    fprintf(ctx.device.fp, "[%s] onExit\n", label_);
}

void ForkScanScene::reset() {}

}  // namespace kait
