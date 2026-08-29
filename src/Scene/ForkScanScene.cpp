#include "ForkScanScene.hpp"
#include <cstdio>

namespace kait {

ForkScanScene::ForkScanScene(BottleDetection& detection, const char* label)
    : detection_(detection), label_(label) {}

void ForkScanScene::onEnter(RobotContext& ctx) {
    ctx.debug.activeScene = label_;
    if (detection_.found()) {
        // 探索シーンで既にボトルが見つかっているため、走査は実施しない
        fprintf(ctx.device.fp, "[%s] 検出済みのためスキップ\n", label_);
        skip_ = true;
        return;
    }
    // 探索で見つからなかった場合の代替フロー（走査本体はスタブ）
    fprintf(ctx.device.fp, "[%s] 走査実行（スタブ）\n", label_);
    detection_.markHandled();
    skip_ = false;
}

SceneStatus ForkScanScene::tick(RobotContext& ctx) {
    if (skip_) {
        return SceneStatus::Done;
    }
    // TODO: 走査本体の実装を追加する
    return SceneStatus::Done;
}

void ForkScanScene::onExit(RobotContext& ctx) {
    ctx.device.motor.setPower(0, 0);
    fprintf(ctx.device.fp, "[%s] onExit\n", label_);
}

void ForkScanScene::reset() {
    skip_ = false;
}

}  // namespace kait