#pragma once

#include "../Control/IScene.hpp"
#include "../Calculation/PidController.hpp"
#include "../Calculation/Odometry.hpp"
#include "../Calculation/utility.hpp"
#include <cstdint>

namespace kait {

// ボトル探索シーン：ソナーで周囲をスキャンし、検知したボトルにマンハッタン距離で接近する。
// 内部ステートマシンで旋回スキャン→検知→X方向移動→Y方向移動を制御する。
class BottleSearchScene : public IScene {
public:
    BottleSearchScene(int32_t detectionThresholdMm = 300,
                      double scanStepDeg = 30.0,
                      int approachSpeed = 35,
                      int pauseTicks = 250);
    void onEnter(RobotContext& ctx) override;
    SceneStatus tick(RobotContext& ctx) override;
    void onExit(RobotContext& ctx) override;
    void reset() override;

private:
    // 内部ステートマシンの状態
    enum class State {
        Measuring,       // ソナーで測定
        Pausing,         // 旋回後の安定待ち
        TurningForScan,  // 次のスキャン角度まで旋回中
        TurningToX,      // X方向へ旋回中
        ApproachingX,    // X方向へ移動中
        TurningToY,      // Y方向へ旋回中
        ApproachingY,    // Y方向へ移動中
        Completed,       // ボトル接近完了
        NotFound         // 360度スキャンしたが未検知
    };

    // 各状態のtick処理
    SceneStatus tickMeasuring(RobotContext& ctx);
    SceneStatus tickPausing(RobotContext& ctx);
    SceneStatus tickTurningForScan(RobotContext& ctx);
    SceneStatus tickTurningToX(RobotContext& ctx);
    SceneStatus tickApproachingX(RobotContext& ctx);
    SceneStatus tickTurningToY(RobotContext& ctx);
    SceneStatus tickApproachingY(RobotContext& ctx);

    // ソナーでボトルを検知し、検知した場合はアプローチ状態に遷移する。
    // 戻り値: 検知した場合true
    bool tryDetectBottle(RobotContext& ctx);

    // 定数
    static constexpr double kPi = 3.14159265358979;
    // 角度の到達判定の許容誤差 [rad]（約3度）
    static constexpr double kAngleTolerance = 0.05;
    // 移動不要とみなす距離閾値 [mm]
    static constexpr double kMinMoveDist = 5.0;

    // パラメータ
    int32_t detectionThresholdMm_;  // ボトル検知距離閾値 [mm]
    double scanStepRad_;            // 1回のスキャン旋回角度 [rad]
    int approachSpeed_;             // 接近時のモーターパワー
    int turnPower_;                 // 旋回時のモーターパワー
    int pauseTicks_;                // 旋回後の安定待ちtick数
    int pauseCounter_;              // 安定待ちカウンタ

    // 状態管理
    State state_;
    int scanCount_;                 // スキャン回数カウント
    int maxScanCount_;              // 最大スキャン回数（360度 / scanStep）
    double scanStartHeading_;       // スキャン旋回開始時のheading [rad]

    // ボトル位置（検知後に設定）
    double targetX_;                // ボトルのX座標 [mm]
    double targetY_;                // ボトルのY座標 [mm]

    // 接近制御用
    double approachStartX_;         // 接近開始X座標 [mm]
    double approachStartY_;         // 接近開始Y座標 [mm]
    double targetHeading_;          // 目標heading [rad]
    double distanceToTravel_;       // 移動すべき距離 [mm]
};

}  // namespace kait
