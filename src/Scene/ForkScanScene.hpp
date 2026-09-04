#pragma once

#include "../Control/IScene.hpp"
#include "../Driving/StraightDriving.hpp"
#include "../Driving/TurnDriving.hpp"
#include "../Driving/TurnToHeadingDriving.hpp"
#include "../Judgement/DistanceJudgement.hpp"
#include "../Judgement/AngleJudgement.hpp"
#include "../Judgement/HeadingJudgement.hpp"
#include "BottleDetection.hpp"
#include <cstdint>

namespace kait {

// フォーク走査の調整値。
// 既定は KAIT-WHALES/poc-forkrunning の app.c に合わせてある。
struct ForkScanSceneConfig {
    double tineForwardMm {500.0};   // 1本ぶん進む距離（poc: FORWARD_MM）
    double tineShiftMm {80.0};      // 次の1本へ横にずらす距離（poc: SIDE_MM）
    int tineCount {10};             // 何本ぶん走査するか（poc: REPEAT_COUNT）
    int drivePower {40};            // 直進の出力（poc: MOTOR_POWER）
    int turnPower {35};             // 旋回の出力（poc: TURN_POWER）
    double turnDeg {90.0};

    // これ以内に何かあればボトルとみなす。
    // 探索シーンと同じく DISTL（getDistance）で見る。
    // TRAW（getRawDistance）と混ぜるとモード切替に毎回50msかかるため揃えること。
    int32_t detectionThresholdMm {200};
    int requiredConsecutive {3};    // 連続何tick検知したら確定とするか

    // 走査を始める前に heading=0（Sumo0e_HeadingResetで定めた、お団子の線に
    // 垂直な基準方向）へ旋回し直すときの許容誤差。
    double headingToleranceRad {0.1};  // 約5.7度
};

// フォーク走査シーン（ET相撲 緩和UC:01: 代替フロー）。
//
// ボトル探索シーンが検知できず BottleDetection::found() が false の
// ときだけ実行される。土俵を櫛の歯（フォーク）のようになぞって総当たりで探す。
//
// 探索シーンは検知できないまま旋回の途中で終わることがあり、そのまま
// フォークの1本目を始めるとお団子の線に対して垂直に進まなくなる。
// そのため走査本体を始める前に、まず heading=0（Sumo0e_HeadingResetで
// 定めた、線に垂直な基準方向）へ旋回し直す。
//
// 1本ぶんの動き（poc-forkrunning の run_sequence_once と同じ）:
//   前進 tineForwardMm → 後退 tineForwardMm → 90度旋回
//   → 横へ tineShiftMm → 270度旋回（元の向きへ戻る）
// これを tineCount 本ぶん繰り返す。旋回は全て同じ向きなので、
// 1本ごとに合計360度回って向きが元へ戻る。
//
// 前進中と横移動中は毎tick超音波を見て、ボトルを見つけた時点で走査を打ち切る。
// そのとき走行体はボトルの正面・至近にいるので、旋回し直さずそのまま押し出しへ渡す。
class ForkScanScene : public IScene {
public:
    ForkScanScene(BottleDetection& detection,
                  const ForkScanSceneConfig& config = ForkScanSceneConfig{},
                  const char* label = "ForkScanScene");

    void onEnter(RobotContext& ctx) override;
    SceneStatus tick(RobotContext& ctx) override;
    void onExit(RobotContext& ctx) override;
    void reset() override;

private:
    enum class State {
        Aligning,   // 走査を始める前に heading=0 へ旋回し直す
        Forward,    // 1本ぶん前進する（ボトルを探しながら）
        Back,       // 同じだけ後退して元の位置へ戻る
        TurnOut,    // 横へ向くために90度旋回
        Shift,      // 次の1本へ横move（ここでもボトルを探す）
        TurnBack,   // 270度旋回して元の向きへ戻る
        Completed,
    };

    // 超音波でボトルを見つけたか（連続検知で確定する）
    bool detectedBottle(RobotContext& ctx);
    // コースのL/Rで旋回方向を反転させた旋回パワー
    int turnPowerFor(const RobotContext& ctx) const;
    // 次の状態へ移りつつ、その状態の判定を初期化する
    void beginStraight(double distanceMm, int power);
    void beginTurn(const RobotContext& ctx, double degrees);

    BottleDetection& detection_;
    ForkScanSceneConfig config_;
    const char* label_;

    TurnToHeadingDriving alignDriving_;
    HeadingJudgement alignJudgement_;
    StraightDriving driving_;
    TurnDriving turnDriving_;
    DistanceJudgement distanceJudgement_;
    AngleJudgement turnJudgement_;

    State state_;
    int tineIndex_;         // 何本目を走査しているか
    int consecutive_;       // 超音波が連続で閾値以内を返した回数
    bool skip_;             // onEnter で決定（true: 走査本体を実行しない）
    bool found_;            // 走査中にボトルを見つけたか
};

}  // namespace kait
