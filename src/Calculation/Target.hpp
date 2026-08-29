#pragma once
#include "utility.hpp"

namespace kait {

// 目標方位角。走行（TurnToHeadingDrivingなど）と判定（HeadingJudgement）が
// この実体を「同じ1つのオブジェクトとして」参照することで、
// 目標値が2箇所に複製されてずれる問題（走行は0.12radで止まるのに判定は0.15radでしか
// 成立しない、といった食い違いによる永久ループ）を構造的に防ぐ。
struct HeadingTarget {
    double headingRad {0.0};
    double toleranceRad {0.05};

    // 目標角度を設定する（±πに正規化する）
    void set(double newHeadingRad) { headingRad = utility::normalizeAngle(newHeadingRad); }
};

// 目標走行距離 [mm]。DistanceJudgement とStraightDriving/LineTrace側の
// 目標保持で共有する。
struct DistanceTarget {
    double distanceMm {0.0};

    void set(double newDistanceMm) { distanceMm = newDistanceMm; }
};

// 目標回転量 [rad]（区間の開始地点からの相対回転量。絶対値だけを比較に使う）。
// AngleJudgement側の目標保持で共有する。
struct AngleTarget {
    double angleRad {0.0};

    void set(double newAngleRad) { angleRad = newAngleRad; }
};

// 目標経過時間 [秒]（区間の開始地点からの相対時間）。ElapsedTimeJudgement が使う。
struct DurationTarget {
    double seconds {0.0};

    void set(double newSeconds) { seconds = newSeconds; }
};

}  // namespace kait
