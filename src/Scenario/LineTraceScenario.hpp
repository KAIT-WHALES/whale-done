#pragma once

#include "../Control/IScenario.hpp"
#include "../Control/SceneRunner.hpp"

namespace kait {

// ライントレース調整用シナリオの調整可能パラメータ。
// 試走会では baseSpeed と PID ゲインをここだけ触って追い込む。
struct LineTraceScenarioConfig {
    int baseSpeed {81};              // 基準速度
    double kp {0.5};                 // Pゲイン
    double ki {0.0};                 // Iゲイン
    double kd {0.0};                 // Dゲイン
    double distanceMm {1000.0};      // stopAtBlueMarker が false のときの走行距離
    double stopSec {1.0};            // 走り終わったあとの停止時間

    // true なら「青を見てから黒に戻るまで」で走る（試走会の既定）。
    // 本番のシナリオ切り替えは青マーカー検知が境目なので、
    // その閾値（ColorThresholds）を試走会で追い込むときに使う。
    bool stopAtBlueMarker {true};

    // 青を「見た」とみなす連続tick数。まっすぐ通過すると青の上にいる
    // 時間が短く、揺れながら通らないとここに届かないことがあるため、
    // 既定は1（一度でも検知したら見たことにする）と緩くしてある。
    int blueSeenConsecutiveCount {1};
};

// ライントレース調整シナリオ（難所ではなく、全難所の土台となる走行の調整用）。
//
// シーン構成:
//   1. ライントレース : DrivingScene(LineTrace, SequentialJudgement(
//                          ColorJudgement(Blue), LineJudgement))
//   2. 停止           : DrivingScene(StopDriving, TimeJudgement)
//
// 既定では「青を見てから黒に戻るまで」ライントレースし、読んだら止まる。
// まっすぐ通過すると青の上にいる時間が短く、連続検知の条件を満たせずに
// 通り過ぎてしまうことがある。青の検知（1段目）はゆるく1回で確定させ、
// その後「黒に戻ったこと」（2段目、反射光ベースの LineJudgement）を
// 確実な終了条件にすることで、揺れが少なくても頑健に検知できるようにしてある。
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
