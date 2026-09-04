#include "BottlePickupScene.hpp"
#include <cstdio>

namespace kait {

BottlePickupScene::BottlePickupScene(DeliveryPlan& plan,
                                     const BottlePickupSceneConfig& config,
                                     const char* label)
    : plan_(plan),
      config_(config),
      label_(label),
      driving_(config.approachPower),
      distanceJudgement_(config.maxApproachMm),
      lastSeen_(CourseColor::Unknown),
      consecutive_(0),
      lastLogged_(CourseColor::Unknown) {}

void BottlePickupScene::onEnter(RobotContext& ctx) {
    ctx.debug.activeScene = label_;
    reset();
    driving_.inspection(ctx);
    distanceJudgement_.setTargetDistance(config_.maxApproachMm);
    distanceJudgement_.reset();
    fprintf(ctx.device.fp,
            "[%s] onEnter: 直進しながら前方のボトルの色を読む（最大%.0f mm）\n",
            label_, config_.maxApproachMm);
}

SceneStatus BottlePickupScene::tick(RobotContext& ctx) {
    // アームが上がっているのでセンサは前を向いている。前方の色を見る
    ColorSensor::HSV hsv {};
    ctx.device.colorSensor.getHSV(hsv);
    const CourseColor seen =
        classifyHsv(hsv.h, hsv.s, hsv.v, ctx.calibration.colorThresholds);

    // いま何色を読んでいるかを伝える。毎tick出すとログが溢れるので、
    // 色が変わったときだけ出す
    if (seen != lastLogged_) {
        fprintf(ctx.device.fp, "[%s] 読み取り中の色: %s\n", label_, toColorName(seen));
        lastLogged_ = seen;
    }

    const bool isBottleColor = (seen == CourseColor::Red ||
                                seen == CourseColor::Blue ||
                                seen == CourseColor::Yellow);

    if (isBottleColor && seen == lastSeen_) {
        ++consecutive_;
    } else {
        lastSeen_ = seen;
        consecutive_ = isBottleColor ? 1 : 0;
    }

    if (consecutive_ >= config_.requiredConsecutive) {
        ctx.device.motor.setPower(0, 0);
        plan_.setColor(seen);
        fprintf(ctx.device.fp, "[%s] ボトルの色を確定: %s\n", label_, toColorName(seen));
        return SceneStatus::Done;
    }

    // 進みすぎたら諦める。色が読めなくても止まらず先へ進めるため
    if (distanceJudgement_.judge(ctx)) {
        ctx.device.motor.setPower(0, 0);
        plan_.setColor(CourseColor::Unknown);
        fprintf(ctx.device.fp,
                "[%s] %.0f mm進んでも色が読めず → デリバリー1点狙いへ\n",
                label_, config_.maxApproachMm);
        return SceneStatus::Done;
    }

    driving_.run(ctx);
    return SceneStatus::Running;
}

void BottlePickupScene::onExit(RobotContext& ctx) {
    ctx.device.motor.setPower(0, 0);
    fprintf(ctx.device.fp, "[%s] onExit\n", label_);
}

void BottlePickupScene::reset() {
    lastSeen_ = CourseColor::Unknown;
    consecutive_ = 0;
    lastLogged_ = CourseColor::Unknown;
    distanceJudgement_.reset();
}

}  // namespace kait
