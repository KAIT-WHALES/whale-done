#include "DrivingScene.hpp"
#include <cstdio>

namespace kait {

DrivingScene::DrivingScene(std::unique_ptr<IDriving> driving,
                           std::unique_ptr<IJudgement> judgement,
                           const char* label)
    : driving_(std::move(driving)),
      judgement_(std::move(judgement)),
      label_(label) {}

void DrivingScene::onEnter(RobotContext& ctx) {
    ctx.debug.activeScene = label_;
    // 走行クラスの事前検査を実行する
    driving_->inspection(ctx);
    // 判定クラスをリセットする（距離判定の開始地点記録など）
    judgement_->reset();
    fprintf(ctx.device.fp, "[%s] onEnter\n", label_);
}

SceneStatus DrivingScene::tick(RobotContext& ctx) {
    // 判定クラスで終了条件をチェックする
    if (judgement_->judge(ctx)) {
        return SceneStatus::Done;
    }
    // 終了条件を満たしていなければ走行を継続する
    driving_->run(ctx);
    return SceneStatus::Running;
}

void DrivingScene::onExit(RobotContext& ctx) {
    // モーターを停止する
    ctx.device.motor.setPower(0, 0);
    fprintf(ctx.device.fp, "[%s] onExit\n", label_);
}

void DrivingScene::reset() {
    judgement_->reset();
}

}  // namespace kait
