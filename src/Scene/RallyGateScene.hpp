#pragma once

#include "../Control/IScene.hpp"
#include "../Calculation/ColorClassifier.hpp"
#include "../Driving/lineTrace.hpp"
#include "../Driving/StraightDriving.hpp"
#include "../Driving/TurnDriving.hpp"
#include "../Judgement/ColorJudgement.hpp"
#include "../Judgement/DistanceJudgement.hpp"
#include "../Judgement/AngleJudgement.hpp"

namespace kait {

// ゲート1つぶんの攻略手順。
struct RallyGate {
    // お団子（右ラインに並ぶ青・赤・黄・緑のマーカー）のどの色まで進むか。
    // 縦方向（Y軸）の位置決めはこの色で行う。
    CourseColor rowMarker {CourseColor::Blue};

    // true  : 90度曲がって通り抜け、バックして戻り、また90度曲がって向きを戻す
    // false : そのまま真っすぐ通り抜ける
    // ゲートの向き（規約5.17.2: 赤=横 / 青=縦 / 黄=横）で決まり、
    // **青（縦）以外＝赤と黄が90度曲がる側**。
    bool turnBeforePass {false};

    // ゲートを通り抜けるまで自律走行で進む距離[mm]。
    // 「走行体全体」が通過して初めて成立する（規約5.17.3）ので車体の全長ぶん必要。
    double passMm {400.0};

    const char* label {"RallyGate"};
};

struct RallyGateSceneConfig {
    int lineTracePower {40};
    int drivePower {35};
    int turnPower {25};
    double turnDeg {90.0};
    int colorConsecutiveCount {3};
    ColorThresholds thresholds {};
};

// ETラリーのゲート1つを通過するシーン。
//
// ET相撲と同じ考え方で、**縦方向（Y軸）はお団子の色マーカーで位置を決め、
// 横方向は自律走行（オドメトリ）で進む**。
//
//   1. お団子の線をライントレースし、目的の色マーカーで止まる（縦方向の軸選定）
//   2. 青（縦）ゲートはそのまま真っすぐ通り抜ける（turnBeforePass = false）
//      赤・黄（横）ゲートは 90度曲がって通り抜け → バックして戻る
//      → また90度曲がって向きを戻す（turnBeforePass = true）
//
// ゲート配置は当日の試走前に公開される（規約6.3.1）ので、
// どの色で止まるか・どちらの通り方か・何mm進むかは全て外から与える。
class RallyGateScene : public IScene {
public:
    RallyGateScene(const RallyGate& gate,
                   const RallyGateSceneConfig& config);

    void onEnter(RobotContext& ctx) override;
    SceneStatus tick(RobotContext& ctx) override;
    void onExit(RobotContext& ctx) override;
    void reset() override;

private:
    enum class State {
        FindRow,      // お団子の色マーカーまでライントレース
        TurnToGate,   // 90度曲がる（turnBeforePass のときだけ）
        PassGate,     // 自律走行でゲートを通り抜ける
        BackOut,      // 通り抜けたぶんバックで戻る（turnBeforePass のときだけ）
        TurnBack,     // 向きを戻す（turnBeforePass のときだけ）
        Completed,
    };

    // コースのL/Rで曲がる向きが反転する
    int turnPowerFor(const RobotContext& ctx) const;

    RallyGate gate_;
    RallyGateSceneConfig config_;

    LineTrace lineTrace_;
    ColorJudgement rowJudgement_;
    StraightDriving forwardDriving_;
    StraightDriving backwardDriving_;
    DistanceJudgement distanceJudgement_;
    TurnDriving turnDriving_;
    AngleJudgement turnJudgement_;

    State state_;
};

}  // namespace kait
