#pragma once

#include "../Control/IScene.hpp"
#include <cstdint>

namespace kait {

struct ArmHomingSceneConfig {
    int power {30};                    // 下げ続けるときの出力
    int32_t stallEncoderTolerance {2}; // これ未満のエンコーダ変化なら「止まっている」とみなす
    double stallTimeSec {0.3};         // この時間動かなければ機械的な下限とみなす
    double timeoutSec {3.0};           // 万一ストールを検出できないときの上限
};

// アームを機械的な下限まで下げて、そこを新しい0度として基準を取り直すシーン。
//
// spikeapi::Motor はコンストラクタで reset_count するので、
// 「生成した瞬間の位置」が0度になる（src/Device/ArmMotor.hpp）。
// 前回の試走の終了位置（アームを上げたまま）を引きずって次の電源投入を
// 迎えると、その上がった位置が新しい0度になってしまい、以降の
// ArmScene の目標角度が軒並みズレる。
//
// カラーセンサはアーム基部にあり、アームが上がっていると前方を向く
// （doc/domain-doc/detail/04_走行体Re-HackS.md）。この状態のまま
// ライントレースを始めると、コース面の色（青マーカーを含む）を
// 一切読めない。これがボトルデリバリーの起点でだけ青検知が失敗する
// 原因になり得る。LineTraceScenario はアームを一切操作しないため、
// この問題が起こりようがない。
//
// 一定出力で下げ続け、エンコーダの値がしばらく変化しなくなったら
// 「機械的な下限に押し当たった」とみなし、そこを新しい0度にする。
// ソフトウェアだけでは分からない絶対位置を、実際に下げ切ることで取り戻す。
class ArmHomingScene : public IScene {
public:
    explicit ArmHomingScene(const ArmHomingSceneConfig& config = ArmHomingSceneConfig{},
                            const char* label = "ArmHomingScene");

    void onEnter(RobotContext& ctx) override;
    SceneStatus tick(RobotContext& ctx) override;
    void onExit(RobotContext& ctx) override;
    void reset() override;

private:
    ArmHomingSceneConfig config_;
    const char* label_;

    double startSec_;
    bool started_;
    bool skip_;

    int32_t lastAngle_;
    double stableStartSec_;
    bool haveLastAngle_;
};

}  // namespace kait
