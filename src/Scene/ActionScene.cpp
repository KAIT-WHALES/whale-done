#include "ActionScene.hpp"

#include <cstdio>

#include "../Driving/StraightDriving.hpp"
#include "../Driving/TurnDriving.hpp"
#include "../Driving/TurnToHeadingDriving.hpp"
#include "../Driving/NullDriving.hpp"
#include "../Driving/lineTrace.hpp"

#include "../Judgement/DistanceJudgement.hpp"
#include "../Judgement/AngleJudgement.hpp"
#include "../Judgement/ElapsedTimeJudgement.hpp"
#include "../Judgement/HeadingJudgement.hpp"
#include "../Judgement/LineJudgement.hpp"
#include "../Judgement/BottleDetectionJudgement.hpp"
#include "../Judgement/SearchResultJudgement.hpp"

namespace kait {

const char* toJapanese(UntilKind kind) {
    switch (kind) {
        case UntilKind::DistanceMm:     return "距離に到達";
        case UntilKind::RotationRad:    return "回転量に到達";
        case UntilKind::Sec:            return "時間が経過";
        case UntilKind::HeadingReached: return "目標の向きに到達";
        case UntilKind::BlackLine:      return "黒線を検知";
        case UntilKind::NearerThanMm:   return "ボトルに接近";
        case UntilKind::BottleFound:    return "ボトルを発見";
    }
    return "不明";
}

ActionScene::ActionScene(const char* label, const ActionSpec& spec)
    : StepScene(label), spec_(spec) {
    headingTarget_.toleranceRad = spec_.toleranceRad;

    driving_ = createDriving();
    step_ = std::make_unique<Step>(*driving_);

    // 観測は終了判定より先に回る（Step::tick の契約）。
    for (int i = 0; i < spec_.observerCount; ++i) {
        step_->addObserver(*spec_.observers[i]);
    }

    // 終了条件は書いた順が優先度になる。
    // 終了理由(StepOutcome)は untils の添字+1 とする（0は kStepRunning の予約値）。
    for (int i = 0; i < spec_.untilCount; ++i) {
        guards_[i] = createJudgement(spec_.untils[i]);
        step_->addGuard(*guards_[i], i + 1);
    }

    // 終了条件が1つも無いシーンは Step を登録しない。
    // StepScene::onEnter がその場でログを出して Failed にするため、
    // 「終了条件の書き忘れ」で走行体が止まらなくなることがない。
    if (spec_.untilCount > 0) {
        addStep(*step_);
    }
}

std::unique_ptr<IDriving> ActionScene::createDriving() const {
    switch (spec_.drive) {
        case DriveKind::Straight:      return std::make_unique<StraightDriving>(spec_.power);
        case DriveKind::LineTrace:     return std::make_unique<LineTrace>(spec_.power);
        case DriveKind::Spin:          return std::make_unique<TurnDriving>(spec_.power);
        case DriveKind::TurnToHeading: return std::make_unique<TurnToHeadingDriving>(headingTarget_, spec_.power);
        case DriveKind::Stay:          break;
    }
    return std::make_unique<NullDriving>();
}

std::unique_ptr<IJudgement> ActionScene::createJudgement(const UntilSpec& until) {
    switch (until.kind) {
        case UntilKind::DistanceMm:
            return std::make_unique<DistanceJudgement>(distanceTarget_);
        case UntilKind::RotationRad:
            return std::make_unique<AngleJudgement>(angleTarget_);
        case UntilKind::Sec:
            return std::make_unique<ElapsedTimeJudgement>(durationTarget_);
        case UntilKind::HeadingReached:
            return std::make_unique<HeadingJudgement>(headingTarget_);
        case UntilKind::BlackLine:
            return std::make_unique<LineJudgement>();
        case UntilKind::NearerThanMm:
            return std::make_unique<BottleDetectionJudgement>(
                *until.sampler, static_cast<int32_t>(until.value));
        case UntilKind::BottleFound:
            return std::make_unique<SearchResultJudgement>(
                *until.sampler, static_cast<int>(until.value));
    }
    return std::make_unique<LineJudgement>();
}

void ActionScene::onSetup(RobotContext& ctx) {
    // 目標値はシーンに入るたびに確定させる。
    // turnToward のように、直前のシーンが終わるまで値が決まらないものがあるため。
    if (spec_.drive == DriveKind::TurnToHeading) {
        headingTarget_.toleranceRad = spec_.toleranceRad;
        headingTarget_.set(spec_.headingRad ? spec_.headingRad(ctx) : 0.0);
    }

    for (int i = 0; i < spec_.untilCount; ++i) {
        const UntilSpec& until = spec_.untils[i];
        switch (until.kind) {
            case UntilKind::DistanceMm:  distanceTarget_.set(until.value); break;
            case UntilKind::RotationRad: angleTarget_.set(until.value);    break;
            case UntilKind::Sec:         durationTarget_.set(until.value); break;
            default: break;  // 目標値を持たない終了条件
        }
    }
}

void ActionScene::onOutcome(StepOutcome outcome, RobotContext& ctx) {
    // ActionScene は Step を1つしか持たないため、どの終了理由でも必ずシーンを終える。
    // どの条件で終わったかは実機ログに残す。
    const int index = outcome - 1;
    if (index >= 0 && index < spec_.untilCount) {
        fprintf(ctx.device.fp, "[%s] %s\n", label(), toJapanese(spec_.untils[index].kind));
    }
    finish(SceneStatus::Done);
}

}  // namespace kait
