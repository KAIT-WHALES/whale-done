#pragma once

#include "../Control/IScenario.hpp"
#include "../Control/SceneRunner.hpp"
#include "../Scene/BottleDetection.hpp"

namespace kait {

// ET相撲シナリオの調整可能パラメータ（doc/sumo.mdの手順1〜6に対応）
struct SumoScenarioConfig {
    // 手順0: デリバリーで行った本数だけ青線を戻り、お団子まで行く
    int blueConsecutiveCount {3};               // 青と連続何tick見たら検知とみなすか
    double dangoTurnDeg {90.0};                 // お団子側へ向くための旋回角
    int dangoTurnPower {-40};                    // その旋回速度
    double findLineMaxMm {600.0};               // 直進してもラインが見つからないときの上限
    int findLinePower {30};                     // ラインを探すときの直進速度

    // 手順1: お団子の青丸からボトル探索位置までの前進量。
    // 実測値（コース図から起こした値ではない）。
    double dangoAdvanceMm {147.6};
    int lineTracePower {30};                    // ライントレースの基準速度

    double headingToleranceRad {0.15};          // 手順2/3: 角度整合の許容誤差（約9度）
    int postureTurnPower {40};                  // 手順2: 姿勢補正の旋回速度

    double scanMaxAngleDeg {180.0};             // 手順3: 最大旋回角
    int scanTurnPower {-30};                     // 手順3: 探索旋回速度（止まらず旋回し続ける）
    int32_t bottleDetectionThresholdMm {200};   // 手順3: TRAWでのボトル検知距離閾値
    int detectRequiredConsecutive {3};          // 手順3: 何tick連続で検知したら確定とするか
    double lineIgnoreMarginRad {10.0 * 3.14159265358979 / 180.0};  // 手順3: 最大旋回角付近で黒線検知を無視する余裕角度（チャタリング対策）

    int approachPower {35};                     // 手順5: 接近時の直進速度
    double catchDistanceMm {60.0};              // 手順5: TRAW実測値でボトルをキャッチしたとみなす距離（目標50mm+余裕10mm）
    int pushTurnPower {35};                     // 手順5: キャッチ後、押し出し方向（左）へ向き直す旋回速度

    int pushPower {40};                         // 手順6: 押し出し速度

    // 手順7: 押し出し後の離脱とライン復帰。
    // 黒線を検知したら少し進み、バックしてボトルを置き去りにする。
    // アームは動かさない（バックするとボトルが自然に外れる）。
    double overrunMm {40.0};                    // 黒線検知後に進む距離
    int overrunPower {40};
    double releaseBackMm {120.0};               // ボトルを離すために下がる距離
    int releaseBackPower {40};
    int recoveryPivotPower {40};                // ライン復帰の軸足旋回の出力
    double recoveryMaxAngleDeg {180.0};         // 旋回しても線に戻れないときの打ち切り角

    // ⚠️急遽の暫定対応。通し走行でだけ true にする。
    // true にすると、お団子の青丸（Sumo0d_ToDangoBlue）を検知した直後に
    // stopAtDangoBlueAdvanceMm だけまっすぐ進んで終わる。
    // 姿勢リセット・ボトル探索・キャッチ・押し出しは一切行わない。
    // 単体で「3: ET相撲」を試すときは false のままにして、本来の相撲の
    // 動きを試せるようにする。
    bool stopAtDangoBlue {false};
    double stopAtDangoBlueAdvanceMm {600.0};
};

// ET相撲シナリオ：doc/sumo.mdの動作シーケンス（手順1〜5）を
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
//   手順3 探索・接近・キャッチ       : BottleScanCatchScene（止まらず旋回し続けながらTRAWで
//                                  探索し、検知したらその場で旋回を止めて直進しキャッチ、
//                                  押し出し方向（左）へ旋回まで一気に行う）
//   緩和UC:01 フォーク走査           : ForkScanScene（探索で検知できなかったときだけ実行）
//   手順5 押し出し                  : DrivingScene(StraightDriving, LineJudgement)
//   離脱とライン復帰                 : SumoReleaseScene
//                                  ＝黒線検知→少し進む→バックしてボトルを離す
//                                    →軸足旋回で黒線へ復帰。ここで相撲は終わり。
//                                    （次のシナリオへは青マーカーではなく「復帰完了」で移る）
//
// 各シーンが BottleDetection を見て自身の実行可否を内部で判断する。
// シナリオは分岐を持たず、SceneRunner::tick を呼ぶだけである。
//
// ⚠️ config.stopAtDangoBlue が true のときは例外で、手順0dの直後に
// 分岐する。手順0e以降（姿勢リセット・ボトル探索・キャッチ・押し出し・
// 離脱復帰）を一切行わず、stopAtDangoBlueAdvanceMm だけ直進して終わる。
class SumoScenario : public IScenario {
public:
    explicit SumoScenario(const SumoScenarioConfig& config = SumoScenarioConfig{});

    void onEnter(RobotContext& ctx) override;
    ScenarioStatus tick(RobotContext& ctx) override;
    void onExit(RobotContext& ctx) override;
    void reset() override;

private:

    SumoScenarioConfig config_;
    SceneRunner sceneRunner_;
    BottleDetection bottleDetection_;
};

}  // namespace kait
