#include "BottleSearchScene.hpp"
#include <cmath>
#include <cstdio>

// TODO
// ボトル検知後に見つけた角度からマンハッタン距離で行くのではなく、基準線をY軸の基準にして接近する。
// 基準線は相撲開始直後の調整の時に、保存しておく必要がありそう。
// 探索の事後条件として基準線に対して平行であることが保証されてるので保存する必要もないかもしれない

namespace kait {

// targetX,YやapproachStartX,YはPositionに保存するようにして、コンストラクタの初期化を減らしたい。
BottleSearchScene::BottleSearchScene(int32_t detectionThresholdMm,
                                     double scanStepDeg,
                                     int approachSpeed,
                                     int pauseTicks)
    : detectionThresholdMm_(detectionThresholdMm),
      scanStepRad_(scanStepDeg * kPi / 180.0),
      approachSpeed_(approachSpeed),
      turnPower_(25), // デバイスパッケージで管理する
      pauseTicks_(pauseTicks),
      pauseCounter_(0),
      state_(State::Measuring),
      scanCount_(0),
      maxScanCount_(static_cast<int>(360.0 / scanStepDeg)),
      scanStartHeading_(0.0),
      targetX_(0.0),
      targetY_(0.0),
      approachStartX_(0.0),
      approachStartY_(0.0),
      targetHeading_(0.0),
      distanceToTravel_(0.0) {}

void BottleSearchScene::onEnter(RobotContext& ctx) {
    ctx.debug.activeScene = "BottleSearch";
    state_ = State::Measuring;
    scanCount_ = 0;
    scanStartHeading_ = ctx.odometry.getPosition().heading;
    fprintf(ctx.device.fp, "[BottleSearch] onEnter: スキャン開始\n");
}

SceneStatus BottleSearchScene::tick(RobotContext& ctx) {
    switch (state_) {
        case State::Measuring:       return tickMeasuring(ctx);
        case State::Pausing:         return tickPausing(ctx);
        case State::TurningForScan:  return tickTurningForScan(ctx);
        // 基準線に対して走行体が平行になるように調整する
        // case State::Adjusting:      return tickAdjusting(ctx);
        case State::TurningToX:      return tickTurningToX(ctx);
        case State::ApproachingX:    return tickApproachingX(ctx);
        case State::TurningToY:      return tickTurningToY(ctx);
        case State::ApproachingY:    return tickApproachingY(ctx);
        case State::Completed:       return SceneStatus::Done;
        case State::NotFound:        return SceneStatus::Done;
    }
    return SceneStatus::Failed;
}

void BottleSearchScene::onExit(RobotContext& ctx) {
    ctx.device.motor.setPower(0, 0);
    fprintf(ctx.device.fp, "[BottleSearch] onExit\n");
}

void BottleSearchScene::reset() {
    state_ = State::Measuring;
    scanCount_ = 0;
}

// ────────────────────────────────────────────
// 各状態のtick処理
// ────────────────────────────────────────────

bool BottleSearchScene::tryDetectBottle(RobotContext& ctx) {
    int32_t distance = ctx.device.ultrasonicSensor.getDistance();
    fprintf(ctx.device.fp, "[BottleSearch] 距離=%d mm\n", distance);

    if (distance <= detectionThresholdMm_ && distance > 0) {
        // ボトル検知：停止して極座標から直交座標に変換する
        ctx.device.motor.setPower(0, 0);
        const auto& pos = ctx.odometry.getPosition();
        targetX_ = pos.x + static_cast<double>(distance) * std::cos(pos.heading);
        targetY_ = pos.y + static_cast<double>(distance) * std::sin(pos.heading);

        double dx = targetX_ - pos.x;
        double dy = targetY_ - pos.y;

        fprintf(ctx.device.fp,
                "[BottleSearch] ボトル検知! 距離=%d mm, dx=%.1f, dy=%.1f\n",
                distance, dx, dy);

        // X方向の移動が不要な場合はY方向へ直接遷
        if (std::abs(dx) < kMinMoveDist) {
            targetHeading_ = (dy >= 0) ? kPi / 2.0 : -kPi / 2.0;
            distanceToTravel_ = std::abs(dy);
            state_ = State::TurningToY;
        } else {
            targetHeading_ = (dx >= 0) ? 0.0 : kPi;
            distanceToTravel_ = std::abs(dx);
            state_ = State::TurningToX;
        }
        return true;
    }
    return false;
}

SceneStatus BottleSearchScene::tickMeasuring(RobotContext& ctx) {
    // 停止状態でソナー計測を行う
    if (tryDetectBottle(ctx)) {
        return SceneStatus::Running;
    }

    // 未検知：次のスキャン方向へ
    scanCount_++;
    if (scanCount_ >= maxScanCount_) {
        fprintf(ctx.device.fp, "[BottleSearch] 360度スキャン完了: ボトル未検知\n");
        state_ = State::NotFound;
        return SceneStatus::Running;
    }

    // 次のスキャン角度へ旋回を開始する
    scanStartHeading_ = ctx.odometry.getPosition().heading;
    state_ = State::TurningForScan;
    return SceneStatus::Running;
}

SceneStatus BottleSearchScene::tickPausing(RobotContext& ctx) {
    pauseCounter_++;
    if (pauseCounter_ >= pauseTicks_) {
        // 安定待ち完了：ソナー測定に遷移する
        state_ = State::Measuring;
    }
    return SceneStatus::Running;
}

SceneStatus BottleSearchScene::tickTurningForScan(RobotContext& ctx) {
    // 旋回中もソナー計測を行い、検知したら即座にアプローチへ遷移する
    if (tryDetectBottle(ctx)) {
        return SceneStatus::Running;
    }

    double currentHeading = ctx.odometry.getPosition().heading;
    double turned = std::abs(currentHeading - scanStartHeading_);

    if (turned >= scanStepRad_) {
        // 目標角度に達したので停止して安定待ちに遷移する
        ctx.device.motor.setPower(0, 0);
        pauseCounter_ = 0;
        state_ = State::Pausing;
        return SceneStatus::Running;
    }

    // 旋回を継続する（常に同じ方向でスキャン）
    ctx.device.motor.setPower(turnPower_, -turnPower_);
    return SceneStatus::Running;
}

SceneStatus BottleSearchScene::tickTurningToX(RobotContext& ctx) {
    double currentHeading = ctx.odometry.getPosition().heading;
    double diff = utility::normalizeAngle(targetHeading_ - currentHeading);

    if (std::abs(diff) < kAngleTolerance) {
        // X方向を向いたので停止して前進を開始する
        ctx.device.motor.setPower(0, 0);
        approachStartX_ = ctx.odometry.getPosition().x;
        approachStartY_ = ctx.odometry.getPosition().y;
        fprintf(ctx.device.fp, "[BottleSearch] X方向旋回完了, 移動距離=%.1f mm\n",
                distanceToTravel_);
        state_ = State::ApproachingX;
        return SceneStatus::Running;
    }

    // 目標角度に向かって旋回する（diffの符号で旋回方向を決定）
    int power = (diff > 0) ? turnPower_ : -turnPower_;
    ctx.device.motor.setPower(power, -power);
    return SceneStatus::Running;
}

SceneStatus BottleSearchScene::tickApproachingX(RobotContext& ctx) {
    const auto& pos = ctx.odometry.getPosition();
    double dx = pos.x - approachStartX_;
    double dy = pos.y - approachStartY_;
    double traveled = std::sqrt(dx * dx + dy * dy);

    if (traveled >= distanceToTravel_) {
        // X方向の移動完了
        ctx.device.motor.setPower(0, 0);
        fprintf(ctx.device.fp, "[BottleSearch] X方向移動完了: %.1f mm\n", traveled);

        // Y方向の残移動距離を計算する
        double remainDy = targetY_ - pos.y;
        if (std::abs(remainDy) < kMinMoveDist) {
            // Y方向の移動が不要な場合は完了
            state_ = State::Completed;
        } else {
            targetHeading_ = (remainDy >= 0) ? kPi / 2.0 : -kPi / 2.0;
            distanceToTravel_ = std::abs(remainDy);
            state_ = State::TurningToY;
        }
        return SceneStatus::Running;
    }

    // 直進を継続する
    ctx.device.motor.setPower(approachSpeed_, approachSpeed_);
    return SceneStatus::Running;
}

SceneStatus BottleSearchScene::tickTurningToY(RobotContext& ctx) {
    double currentHeading = ctx.odometry.getPosition().heading;
    double diff = utility::normalizeAngle(targetHeading_ - currentHeading);

    if (std::abs(diff) < kAngleTolerance) {
        // Y方向を向いたので停止して前進を開始する
        ctx.device.motor.setPower(0, 0);
        approachStartX_ = ctx.odometry.getPosition().x;
        approachStartY_ = ctx.odometry.getPosition().y;
        fprintf(ctx.device.fp, "[BottleSearch] Y方向旋回完了, 移動距離=%.1f mm\n",
                distanceToTravel_);
        state_ = State::ApproachingY;
        return SceneStatus::Running;
    }

    // 目標角度に向かって旋回する
    int power = (diff > 0) ? turnPower_ : -turnPower_;
    ctx.device.motor.setPower(power, -power);
    return SceneStatus::Running;
}

SceneStatus BottleSearchScene::tickApproachingY(RobotContext& ctx) {
    const auto& pos = ctx.odometry.getPosition();
    double dx = pos.x - approachStartX_;
    double dy = pos.y - approachStartY_;
    double traveled = std::sqrt(dx * dx + dy * dy);

    if (traveled >= distanceToTravel_) {
        // Y方向の移動完了：ボトル接近完了
        ctx.device.motor.setPower(0, 0);
        fprintf(ctx.device.fp, "[BottleSearch] Y方向移動完了: %.1f mm → ボトル接近完了\n",
                traveled);
        state_ = State::Completed;
        return SceneStatus::Running;
    }

    // 直進を継続する
    ctx.device.motor.setPower(approachSpeed_, approachSpeed_);
    return SceneStatus::Running;
}

}  // namespace kait
