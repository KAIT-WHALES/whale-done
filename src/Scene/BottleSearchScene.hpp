#pragma once

#include "StepScene.hpp"
#include "../Driving/TurnDriving.hpp"
#include "../Driving/NullDriving.hpp"
#include "../Judgement/AngleJudgement.hpp"
#include "../Judgement/LineAbortJudgement.hpp"
#include "../Judgement/ElapsedTimeJudgement.hpp"
#include "../Judgement/SearchResultJudgement.hpp"
#include "../Calculation/Target.hpp"
#include "../Calculation/BottleSampler.hpp"

namespace kait {

// ── シーンクラスを書くときの手本 ──────────────────────────────────
// 単純なシーン（走行1つ＋終了条件いくつか）は、シナリオの compose() に1行で書く
// （doc/design/scene-guide.md）。このクラスが残っているのは、1つのシーンの中で
// 条件によって次にやることが変わる＝旋回と停止監視を往復する状態機械だからである。
// 同じ形が必要になったら、このクラスをそのまま真似るのが早い。
// ───────────────────────────────────────────────────────────────
//
// ET相撲 手順3：距離センサで「力士ボトル」の存在を検知しながら、その場旋回で探索する。
// 直前の手順2で既に heading=0 へ合わせてあるため、このシーンは自分で姿勢補正しない
// （2段の状態機械を持たないよう、旋回(Turning)と停止監視(Pausing)の2つのStepと
//   その遷移表だけでこのシーン全体を表す）。
//
//   旋回Step  --SegmentEnd--> 停止Step
//             --LineFound---> シーン終了（未発見。sampler.found()==falseのまま）
//   停止Step  --BottleFound-> sampler.commitDetection() → シーン終了（発見）
//             --PauseEnd----> 累計角>=最大角 ? シーン終了（未発見） : 旋回Step
//
// 黒線検知（LineAbortJudgement）は doc/sumo.md の「終了条件A（最優先）」どおり、
// 旋回中・停止中の両方のStepで最優先のGuardとして評価する。
class BottleSearchScene : public StepScene {
public:
    struct Config {
        double maxScanAngleRad;
        double scanStepAngleRad;
        double scanPauseSec;
        int turnPower;               // 符号込み。負値で左旋回（TurnDrivingの極性）
        int requiredHits;            // 停止区間で「発見」と判定するのに必要なヒット数
        int32_t bottleDetectionThresholdMm;
        double lineIgnoreMarginRad;  // 最大旋回角付近で黒線検知を無視する余裕角度
        double minArmRotationRad;    // 開始ラインの誤検知を無視する最低旋回量
    };

    BottleSearchScene(BottleSampler& sampler, const Config& config,
                       const char* label = "Sumo3_BottleSearch");

protected:
    void onSetup(RobotContext& ctx) override;
    void onOutcome(StepOutcome outcome, RobotContext& ctx) override;

private:
    enum Outcome : StepOutcome {
        kLineFound = 1,
        kSegmentEnd = 2,
        kBottleFound = 3,
        kPauseEnd = 4,
    };
    enum StepIndex {
        kTurningIndex = 0,
        kPausingIndex = 1,
    };

    void beginNextSegment();

    BottleSampler& sampler_;
    Config config_;

    double scanStartRotationRad_;
    double completedScanAngleRad_;
    double currentSegmentAngleRad_;

    AngleTarget segmentAngleTarget_;
    TurnDriving turningDriving_;
    AngleJudgement segmentAngleGuard_;
    LineAbortJudgement lineAbortGuard_;
    Step turningStep_;

    NullDriving pausingDriving_;
    DurationTarget pauseTarget_;
    ElapsedTimeJudgement pauseEndGuard_;
    SearchResultJudgement bottleFoundGuard_;
    Step pausingStep_;
};

}  // namespace kait
