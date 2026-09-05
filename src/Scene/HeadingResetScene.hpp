#pragma once

#include "../Control/IScene.hpp"
#include "../Driving/lineTrace.hpp"
#include "../Judgement/DistanceJudgement.hpp"

namespace kait {

struct HeadingResetSceneConfig {
    int baseSpeed {35};
    double kp {0.7};
    double ki {0.0};
    double kd {0.0};
    // このぶんライントレースで直進すれば、線と平行になっているとみなす距離。
    // 実機で実測した値（お団子の青丸を検知してから約160mm）
    double distanceMm {160.0};
};

// 黒線を基準に車体の向きを出し直すシーン。
//
// ジャイロの heading はキャリブレーション時の向きが0のまま最後まで使われるので、
// コースを回るうちに「heading=0＝黒ラインと平行」が成り立たなくなる。
// そこで**線に沿ってdistanceMmだけ直進すれば平行になっている**とみなし、
// その時点の向きを新しい0にする。
//
// 以前はライントレースのPIDが出す旋回操作量が小さいまま一定tick続いたことを
// 「線に沿えている」の判定に使っていたが、指定距離だけ進めば十分という
// 判断に切り替えた。
class HeadingResetScene : public IScene {
public:
    explicit HeadingResetScene(const HeadingResetSceneConfig& config,
                               const char* label = "HeadingResetScene");

    void onEnter(RobotContext& ctx) override;
    SceneStatus tick(RobotContext& ctx) override;
    void onExit(RobotContext& ctx) override;
    void reset() override;

private:
    HeadingResetSceneConfig config_;
    const char* label_;

    LineTrace lineTrace_;
    DistanceJudgement distanceJudgement_;
};

}  // namespace kait
