#pragma once

#include "../Control/IScene.hpp"
#include "../Judgement/AngleJudgement.hpp"
#include "../Judgement/HeadingJudgement.hpp"
#include "../Judgement/LineJudgement.hpp"
#include "../Judgement/BottleDetectionJudgement.hpp"
#include "../Driving/TurnDriving.hpp"
#include "../Driving/TurnToHeadingDriving.hpp"
#include "BottlePositionCalculator.hpp"
#include <cstdint>
#include <memory>

namespace kait {

struct BottleSearchSceneConfig {
    double maxScanAngleRad;
    double scanStepAngleRad;
    double scanPauseSec;
    int32_t bottleDetectionThresholdMm;
    int turnPower;
    double headingToleranceRad;
    double lineIgnoreMarginRad;  // 最大旋回角付近の黒線検知を無視する余裕角度（チャタリング対策）
};

// ボトル探索シーン（ET相撲 手順3/4）。
// SumoScenario が 2 インスタンス登録し、1回目と2回目を実行する。
// ボトル検知しても探索を終了せず計測結果を蓄積し続ける。
// 黒線検知（最大旋回角付近を除く）で探索を終了する。
// 2回目のインスタンス（isFinalAttempt = true）の onExit で finalize() を呼ぶ。
class BottleSearchScene : public IScene {
public:
    BottleSearchScene(BottlePositionCalculator& calculator,
                      const BottleSearchSceneConfig& config,
                      bool isFinalAttempt,
                      const char* label = "BottleSearchScene");

    void onEnter(RobotContext& ctx) override;
    SceneStatus tick(RobotContext& ctx) override;
    void onExit(RobotContext& ctx) override;
    void reset() override;

private:
    enum class State {
        Aligning,  // 探索前に手順2の姿勢（heading=0）へ合わせる
        Scanning,  // 左旋回と停止を繰り返してソナーで探索中
    };

    enum class ScanPhase {
        Turning,
        Pausing,
    };

    SceneStatus tickAligning(RobotContext& ctx);
    SceneStatus tickScanning(RobotContext& ctx);
    SceneStatus runScanStep(RobotContext& ctx);
    void beginScanning(RobotContext& ctx);
    void beginNextScanSegment();
    void beginHeadingAlign(RobotContext& ctx, const char* reason);
    bool shouldAbortByLine(RobotContext& ctx);
    void finishSearch(RobotContext& ctx, const char* reason);

    BottlePositionCalculator& calculator_;
    const char* label_;
    BottleSearchSceneConfig config_;
    bool isFinalAttempt_;

    // 探索フェーズで使う走行・判定クラス
    TurnDriving scanDriving_;
    TurnToHeadingDriving recoveryDriving_;
    AngleJudgement segmentAngleJudgement_;
    AngleJudgement lineAbortArmJudgement_;  // 開始ラインを外すまでの最低旋回角
    HeadingJudgement recoveryJudgement_;

    std::unique_ptr<IJudgement> lineJudgement_;
    std::unique_ptr<IJudgement> bottleJudgement_;  // BottleDetectionJudgement

    double completedScanAngleRad_;
    double currentSegmentAngleRad_;
    double pauseStartSec_;
    bool lineAbortArmed_;  // 開始ラインを外したあと、黒線終了条件を有効にする
    State state_;
    ScanPhase scanPhase_;
};

}  // namespace kait