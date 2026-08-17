#pragma once

#include "../Control/IScene.hpp"
#include "../Judgement/AngleJudgement.hpp"
#include "../Judgement/SonarJudgement.hpp"
#include "../Judgement/LineJudgement.hpp"
#include "../Judgement/HeadingJudgement.hpp"
#include "../Driving/TurnDriving.hpp"
#include "../Driving/TurnToHeadingDriving.hpp"
#include "BottleDetection.hpp"
#include <cstdint>

namespace kait {

struct BottleSearchSceneConfig {
    double maxScanAngleRad;
    double scanStepAngleRad;
    double scanPauseSec;
    int32_t bottleDetectionThresholdMm;
    int turnPower;
    double headingToleranceRad;
};

// 力士ボトル探索シーン（ET相撲 手順3/4）。
// 左方向へ一定角度ずつその場旋回し、区間ごとに停止してソナーで力士ボトルを探索する。
// 探索開始前に手順2の姿勢（heading=0）へ合わせる。2回目の探索も同じ姿勢から始める。
//   終了条件A（ライン検知、最優先）: 開始時は右ライン上にいるため、一度ラインを外してから
//                            黒ラインを検知したら旋回途中でも即座に終了（未発見）。
//   終了条件B（ボトル発見）: ソナーでボトルを検知したら停止して検知情報を記録し、
//                            右旋回で手順2の姿勢（heading=0）に復帰してから終了（発見）。
//   条件A/Bのいずれも満たさないまま最大旋回角に達した場合も終了する（未発見）。
// 同じクラスを手順3・手順4の両方でインスタンス化して使う。
class BottleSearchScene : public IScene {
public:
    BottleSearchScene(BottleDetection& detection,
                       const BottleSearchSceneConfig& config,
                       const char* label = "BottleSearchScene");

    void onEnter(RobotContext& ctx) override;
    SceneStatus tick(RobotContext& ctx) override;
    void onExit(RobotContext& ctx) override;
    void reset() override;

private:
    enum class State {
        Aligning,    // 探索前に手順2の姿勢（heading=0）へ合わせる
        Scanning,    // 左旋回と停止を繰り返してソナーで探索中
        Recovering,  // ボトル発見後、手順2の姿勢へ復帰中
    };

    enum class ScanPhase {
        Turning,
        Pausing,
    };

    SceneStatus tickAligning(RobotContext& ctx);
    SceneStatus tickScanning(RobotContext& ctx);
    SceneStatus tickRecovering(RobotContext& ctx);
    void beginScanning(RobotContext& ctx);
    void beginNextScanSegment();
    void beginHeadingAlign(RobotContext& ctx, const char* reason);
    void recordDetection(RobotContext& ctx, int32_t distanceMm);

    BottleDetection& detection_;
    const char* label_;
    BottleSearchSceneConfig config_;

    // 探索フェーズで使う走行・判定クラス
    TurnDriving scanDriving_;
    AngleJudgement segmentAngleJudgement_;
    AngleJudgement lineAbortArmJudgement_;  // 開始ラインを外すまでの最低旋回角
    SonarJudgement bottleJudgement_;
    LineJudgement lineJudgement_;
    double completedScanAngleRad_;
    double currentSegmentAngleRad_;
    double pauseStartSec_;
    ScanPhase scanPhase_;

    // 姿勢復帰フェーズで使う走行・判定クラス
    TurnToHeadingDriving recoveryDriving_;
    HeadingJudgement recoveryJudgement_;

    State state_;
    bool lineAbortArmed_;  // 開始ラインを外したあと、終了条件Aを有効にする
};

}  // namespace kait
