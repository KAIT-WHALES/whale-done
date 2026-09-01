#include "ColorReadScene.hpp"
#include <cstdio>

namespace kait {

ColorReadScene::ColorReadScene(DeliveryPlan& plan,
                               const ColorReadSceneConfig& config,
                               const char* label)
    : plan_(plan),
      config_(config),
      label_(label),
      startSec_(0.0),
      started_(false),
      redVotes_(0),
      blueVotes_(0),
      yellowVotes_(0),
      otherVotes_(0) {}

void ColorReadScene::onEnter(RobotContext& ctx) {
    ctx.debug.activeScene = label_;
    reset();
    // 読み取り中は動かさない（走行中だと色が混ざる）
    ctx.device.motor.setPower(0, 0);
    fprintf(ctx.device.fp, "[%s] onEnter: %.2f秒かけて色を読み取ります\n",
            label_, config_.samplingSec);
}

SceneStatus ColorReadScene::tick(RobotContext& ctx) {
    if (!started_) {
        startSec_ = ctx.elapsedSec;
        started_ = true;
    }

    // 停止を維持したままサンプリングする
    ctx.device.motor.setPower(0, 0);

    ColorSensor::HSV hsv {};
    ctx.device.colorSensor.getHSV(hsv);
    switch (classifyHsv(hsv.h, hsv.s, hsv.v, config_.thresholds)) {
        case CourseColor::Red:    ++redVotes_;    break;
        case CourseColor::Blue:   ++blueVotes_;   break;
        case CourseColor::Yellow: ++yellowVotes_; break;
        default:                  ++otherVotes_;  break;
    }

    if ((ctx.elapsedSec - startSec_) < config_.samplingSec) {
        return SceneStatus::Running;
    }

    plan_.setColor(decideColor());
    return SceneStatus::Done;
}

CourseColor ColorReadScene::decideColor() const {
    CourseColor best = CourseColor::Red;
    int bestVotes = redVotes_;
    if (blueVotes_ > bestVotes) {
        best = CourseColor::Blue;
        bestVotes = blueVotes_;
    }
    if (yellowVotes_ > bestVotes) {
        best = CourseColor::Yellow;
        bestVotes = yellowVotes_;
    }

    // 得票が少なすぎるときは読めなかったものとして扱う
    if (bestVotes < config_.minimumVoteCount) {
        return CourseColor::Unknown;
    }
    return best;
}

void ColorReadScene::onExit(RobotContext& ctx) {
    fprintf(ctx.device.fp,
            "[%s] onExit: 判別=%s (赤%d/青%d/黄%d/その他%d)\n",
            label_, toColorName(plan_.color()),
            redVotes_, blueVotes_, yellowVotes_, otherVotes_);
    ctx.device.motor.setPower(0, 0);
}

void ColorReadScene::reset() {
    startSec_ = 0.0;
    started_ = false;
    redVotes_ = 0;
    blueVotes_ = 0;
    yellowVotes_ = 0;
    otherVotes_ = 0;
}

}  // namespace kait
