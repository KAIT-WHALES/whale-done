#pragma once

#include "../Control/IScene.hpp"
#include "../Driving/StraightDriving.hpp"
#include "../Driving/PivotTurnDriving.hpp"
#include "../Judgement/DistanceJudgement.hpp"
#include "../Judgement/AngleJudgement.hpp"
#include "../Judgement/LineJudgement.hpp"

namespace kait {

struct SumoReleaseSceneConfig {
    double overrunMm {40.0};          // 黒線検知後にもう少し進む距離
    int overrunPower {30};
    double releaseBackMm {120.0};     // ボトルを置き去りにするために下がる距離
    int releaseBackPower {30};
    int pivotPower {25};              // ライン復帰の軸足旋回の出力
    double maxAngleDeg {180.0};       // 旋回しても線に戻れないときの打ち切り角
};

// ET相撲の離脱とライン復帰シーン（手順7）。
//
// 押し出しシーンが黒線を検知して終わったあとを受け持つ:
//
//   1. 少し進む            土俵の外までボトルを送り切る
//   2. バックして離す      アームは動かさない。下がるとボトルが自然に外れる
//   3. 軸足旋回でライン復帰 黒線を再検知するまで片輪を軸に回る
//
// 規約5.15の成立条件は「底面が接地して静止」なので、離れたあとに
// 触って倒すと0点になる。だからバックで抜くのであってアームは開かない。
//
// **相撲シナリオの終わりはこのシーンの完了（＝ライン復帰完了）であり、
// 次のシナリオへは青マーカー検知ではなくここで移る。**
class SumoReleaseScene : public IScene {
public:
    SumoReleaseScene(const SumoReleaseSceneConfig& config,
                     const char* label = "SumoReleaseScene");

    void onEnter(RobotContext& ctx) override;
    SceneStatus tick(RobotContext& ctx) override;
    void onExit(RobotContext& ctx) override;
    void reset() override;

private:
    enum class State {
        Overrun,      // 黒線検知後に少し進む
        ReleaseBack,  // バックしてボトルを離す
        Recovering,   // 軸足旋回で黒線へ戻る
        Completed,
    };

    SumoReleaseSceneConfig config_;
    const char* label_;

    StraightDriving forwardDriving_;
    StraightDriving backwardDriving_;
    DistanceJudgement distanceJudgement_;
    PivotTurnDriving pivotDriving_;
    LineJudgement lineJudgement_;
    AngleJudgement pivotLimitJudgement_;  // 回りすぎたときの打ち切り

    State state_;
};

}  // namespace kait
