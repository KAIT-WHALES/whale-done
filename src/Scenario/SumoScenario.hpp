#pragma once

#include "../Control/IScenario.hpp"
#include "../Control/SceneRunner.hpp"
#include "../Scene/BottleDetection.hpp"
#include "../Scene/BottlePositionCalculator.hpp"

namespace kait {

// ET相撲シナリオの調整可能パラメータ（doc/sumo.mdの手順1〜6に対応）
struct SumoScenarioConfig {
    // 手順0: デリバリーで行った本数だけ青線を戻り、お団子まで行く
    int blueConsecutiveCount {3};               // 青と連続何tick見たら検知とみなすか
    double dangoTurnDeg {90.0};                 // お団子側へ向くための旋回角
    int dangoTurnPower {25};                    // その旋回速度
    double findLineMaxMm {600.0};               // 直進してもラインが見つからないときの上限
    int findLinePower {30};                     // ラインを探すときの直進速度

    // 手順1: お団子の青丸からボトル探索位置までの前進量。
    // 実測値（コース図から起こした値ではない）。
    double dangoAdvanceMm {147.6};
    int lineTracePower {40};                    // ライントレースの基準速度

    double headingToleranceRad {0.15};          // 手順2/3/5: 角度整合の許容誤差（約9度）
    int postureTurnPower {25};                  // 手順2: 姿勢補正の旋回速度

    double scanMaxAngleDeg {180.0};             // 手順3/4: 最大旋回角
    double scanStepAngleDeg {30.0};              // 手順3/4: 1回の探索旋回角
    double scanPauseSec {0.3};                   // 手順3/4: 各旋回後の停止時間
    int scanTurnPower {25};                     // 手順3/4: 探索旋回速度
    int32_t bottleDetectionThresholdMm {200};   // 手順3/4: ボトル検知距離閾値
    double lineIgnoreMarginRad {10.0 * 3.14159265358979 / 180.0};  // 手順3/4: 最大旋回角付近で黒線検知を無視する余裕角度（チャタリング対策）

    int approachTurnPower {25};                 // 手順5: 接近時の旋回速度
    int approachPower {35};                     // 手順5: 接近時の直進速度
    double minMoveDistanceMm {10.0};            // 手順5: 移動不要とみなす距離

    int pushPower {40};                         // 手順6: 押し出し速度

    // 手順7: 押し出し後の離脱とライン復帰。
    // 黒線を検知したら少し進み、バックしてボトルを置き去りにする。
    // アームは動かさない（バックするとボトルが自然に外れる）。
    double overrunMm {40.0};                    // 黒線検知後に進む距離
    int overrunPower {30};
    double releaseBackMm {120.0};               // ボトルを離すために下がる距離
    int releaseBackPower {30};
    int recoveryPivotPower {25};                // ライン復帰の軸足旋回の出力
    double recoveryMaxAngleDeg {180.0};         // 旋回しても線に戻れないときの打ち切り角
};

// ET相撲シナリオ：doc/sumo.mdの動作シーケンス（手順1〜6）を
// 判定パッケージ・走行パッケージを組み合わせたシーンの列として構築する。
//
// シーン構成:
//   手順0a お団子へ戻る             : DrivingScene(LineTrace, ColorCountJudgement(Blue, N))
//                                   N はデリバリーが ctx.mission に残した本数。
//                                   来た道を同じ本数だけ戻る
//   手順0b お団子側へ旋回            : DrivingScene(TurnDriving, AngleJudgement(90度))
//   手順0c ラインを探す              : DrivingScene(StraightDriving, LineJudgement)
//   手順0d お団子の青丸まで          : DrivingScene(LineTrace, ColorJudgement(Blue))
//   手順0e 姿勢リセット              : HeadingResetScene（線と平行になった向きを0にする）
//   手順1 前進                      : DrivingScene(StraightDriving, DistanceJudgement)
//                                   お団子の青丸から dangoAdvanceMm だけ進む
//   手順2 姿勢補正                  : DrivingScene(TurnToHeadingDriving, HeadingJudgement)
//   手順3/4 ボトル探索（必ず2回）    : BottleSearchScene × 2（両方とも探索を完走し、
//                                  検知結果をBottlePositionCalculatorで累積・平均する）
//   緩和UC:01 フォーク走査           : ForkScanScene（2回の探索で検知が0回のときだけ実行）
//   手順5 接近・回り込み            : BottleApproachScene（Y軸→X軸(左)の順で移動）
//   手順6 押し出し                  : DrivingScene(StraightDriving, LineJudgement)
//   手順7 離脱とライン復帰           : SumoReleaseScene
//                                  ＝黒線検知→少し進む→バックしてボトルを離す
//                                    →軸足旋回で黒線へ復帰。ここで相撲は終わり。
//                                    （次のシナリオへは青マーカーではなく「復帰完了」で移る）
//
// 各シーンが BottleDetection を見て自身の実行可否を内部で判断する。
// シナリオは分岐を持たず、SceneRunner::tick を呼ぶだけである。
class SumoScenario : public IScenario {
public:
    explicit SumoScenario(const SumoScenarioConfig& config = SumoScenarioConfig{});

    void onEnter(RobotContext& ctx) override;
    ScenarioStatus tick(RobotContext& ctx) override;
    void onExit(RobotContext& ctx) override;
    void reset() override;

private:
    // シーン列のインデックス（onEnterでのaddScene順と対応させる）
    enum SceneIndex {
        kReturnToNthBlue = 0,
        kTurnToDango = 1,
        kFindLine = 2,
        kToDangoBlue = 3,
        kHeadingReset = 4,
        kAdvance = 5,
        kPostureAlign = 6,
        kSearchAttempt1 = 7,
        kSearchAttempt2 = 8,
        kForkScan = 9,
        kBottleApproach = 10,
        kPush = 11,
        kRelease = 12,
    };

    SumoScenarioConfig config_;
    SceneRunner sceneRunner_;
    BottleDetection bottleDetection_;
    BottlePositionCalculator bottleCalculator_ {bottleDetection_};
};

}  // namespace kait
