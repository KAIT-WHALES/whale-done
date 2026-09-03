#pragma once

#include "../Control/IScenario.hpp"
#include "../Control/SceneRunner.hpp"

namespace kait {

// ライントレース調整用シナリオの調整可能パラメータ。
// 試走会では baseSpeed と PID ゲインをここだけ触って追い込む。
struct LineTraceScenarioConfig {
    int baseSpeed {40};              // 基準速度
    double kp {0.7};                 // Pゲイン
    double ki {0.0};                 // Iゲイン
    double kd {0.0};                 // Dゲイン
    double distanceMm {1000.0};      // stopAtBlueMarker が false のときの走行距離
    double stopSec {1.0};            // 走り終わったあとの停止時間

    // true なら青マーカーを検知するまで走る（試走会の既定）。
    // 本番のシナリオ切り替えは青マーカー検知が境目なので、
    // その閾値（ColorThresholds）を試走会で追い込むときに使う。
    bool stopAtBlueMarker {true};
    int blueConsecutiveCount {3};
};

// ライントレース調整シナリオ（難所ではなく、全難所の土台となる走行の調整用）。
//
// シーン構成:
//   1. ライントレース : DrivingScene(LineTrace, ColorJudgement(Blue))
//   2. 停止           : DrivingScene(StopDriving, TimeJudgement)
//
// 既定ではカラーセンサが青線を読むまでライントレースし、読んだら止まる。
// PIDゲインが合っているか、基準速度を上げられるかを短時間で繰り返し確認する。
class LineTraceScenario : public IScenario {
public:
    explicit LineTraceScenario(const LineTraceScenarioConfig& config = LineTraceScenarioConfig{});

    void onEnter(RobotContext& ctx) override;
    ScenarioStatus tick(RobotContext& ctx) override;
    void onExit(RobotContext& ctx) override;
    void reset() override;

private:
    LineTraceScenarioConfig config_;
    SceneRunner sceneRunner_;
};

}  // namespace kait
