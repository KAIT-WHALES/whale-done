#pragma once

#include "../Control/IScene.hpp"
#include "../Judgement/AngleJudgement.hpp"
#include "../Judgement/HeadingJudgement.hpp"
#include "../Judgement/LineJudgement.hpp"
#include "../Judgement/TrawDistanceJudgement.hpp"
#include "../Driving/TurnDriving.hpp"
#include "../Driving/StraightDriving.hpp"
#include "../Driving/TurnToHeadingDriving.hpp"
#include "BottleDetection.hpp"
#include <cstdint>

namespace kait {

struct BottleScanCatchSceneConfig {
    double scanMaxAngleRad;
    int scanTurnPower;
    int32_t bottleDetectionThresholdMm;
    int detectRequiredConsecutive;
    double lineIgnoreMarginRad;  // 最大旋回角付近の黒線検知を無視する余裕角度（チャタリング対策）

    int approachPower;
    double catchDistanceMm;

    double headingToleranceRad;
    int turnPower;  // キャッチ後に押し出し方向（左）へ向き直す旋回速度
};

// ボトル探索〜接近〜キャッチシーン（ET相撲 手順3〜6を統合）。
//
// 以前は30度ずつ旋回して止まり、ソナー(DISTL)を確認してからまた旋回する
// 「discreteな2回探索＋位置平均＋姿勢を計算し直して接近」という構成だったが、
// 止まらず旋回し続けながらTRAW(生の往復エコー時間)を毎tick監視する方式に変えた。
// 継続的に見る分、途中で止まって確認する隙間ができないので探索は1回でよい。
//
// 流れ:
//   1. 左へその場旋回し続けながら毎tick TRAW を見る
//   2. ボトルを検知（連続tickでしきい値以内）したらその場で旋回を止める
//   3. そのまま直進し、TRAW がキャッチ距離以下になるまで進む（キャッチ）
//   4. 押し出し方向（左、doc/sumo.md の絶対制約）へその場旋回して完了する
//
// 最大旋回角に達しても検知できなかった場合、または黒線を検知した場合は
// 見つからなかったとして終わる（BottleDetection::setFound(false)）。
// 後続の ForkScanScene が found() を見て代替フローを実行する。
class BottleScanCatchScene : public IScene {
public:
    BottleScanCatchScene(BottleDetection& detection,
                         const BottleScanCatchSceneConfig& config,
                         const char* label = "BottleScanCatchScene");

    void onEnter(RobotContext& ctx) override;
    SceneStatus tick(RobotContext& ctx) override;
    void onExit(RobotContext& ctx) override;
    void reset() override;

private:
    enum class State {
        Scanning,
        Approaching,
        TurningToPush,
        Completed,
    };

    SceneStatus tickScanning(RobotContext& ctx);
    SceneStatus tickApproaching(RobotContext& ctx);
    SceneStatus tickTurningToPush(RobotContext& ctx);
    bool shouldAbortByLine(RobotContext& ctx);

    BottleDetection& detection_;
    const char* label_;
    BottleScanCatchSceneConfig config_;

    TurnDriving scanDriving_;
    StraightDriving approachDriving_;
    TurnToHeadingDriving pushTurnDriving_;

    AngleJudgement maxAngleJudgement_;
    AngleJudgement nearMaxAngleJudgement_;  // maxAngle - lineIgnoreMargin に達したか
    AngleJudgement lineAbortArmJudgement_;  // 開始ラインを外すまでの最低旋回角
    TrawDistanceJudgement detectJudgement_;
    TrawDistanceJudgement catchJudgement_;
    HeadingJudgement pushHeadingJudgement_;
    LineJudgement lineJudgement_;

    bool lineAbortArmed_;
    State state_;
};

}  // namespace kait
