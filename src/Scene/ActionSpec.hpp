#pragma once
#include <cstdint>
#include <functional>

#include "../Control/Step.hpp"
#include "../Calculation/IStepObserver.hpp"
#include "../Calculation/utility.hpp"

namespace kait {

class BottleSampler;

// 「どうやって走るか」。ActionScene が具象の走行クラスへ対応付ける。
enum class DriveKind {
    Straight,       // まっすぐ進む            → StraightDriving
    LineTrace,      // 黒線をなぞって進む      → LineTrace
    Spin,           // その場で回る            → TurnDriving
    TurnToHeading,  // 決めた向きに向き直る    → TurnToHeadingDriving
    Stay,           // 止まったまま            → NullDriving
};

// 「いつ止まるか」。ActionScene が具象の判定クラスへ対応付ける。
enum class UntilKind {
    DistanceMm,      // その距離だけ進んだ            → DistanceJudgement
    RotationRad,     // その角度だけ回った            → AngleJudgement
    Sec,             // その秒数が過ぎた              → ElapsedTimeJudgement
    HeadingReached,  // 目標の向きに着いた            → HeadingJudgement
    BlackLine,       // 黒線を見つけた                → LineJudgement
    NearerThanMm,    // ボトルがその距離まで近づいた  → BottleDetectionJudgement
    BottleFound,     // ボトルを指定回数以上検知した  → SearchResultJudgement
};

// 実機ログに出す終了理由の名前（「なぜ次のシーンに進んだか」を読めるようにする）。
const char* toJapanese(UntilKind kind);

struct UntilSpec {
    UntilKind kind {UntilKind::HeadingReached};
    double value {0.0};              // mm / rad / 秒 / 件数。kindごとに意味が変わる
    BottleSampler* sampler {nullptr};  // NearerThanMm / BottleFound でのみ使う
};

// シーン1つぶんの「走り方＋終了条件」を表すただの値。
// SceneHandle のメソッドチェーンがこれを組み立て、ActionScene が実体化する。
// ポインタ以外の参照を持たないので、自由にコピーしてよい。
struct ActionSpec {
    DriveKind drive {DriveKind::Stay};
    int power {0};
    double toleranceRad {utility::degToRad(9.0)};

    // TurnToHeading の目標方位 [rad]。探索完了後にしか値が決まらない場合があるため
    // （turnToward）、シーン開始時に評価する遅延評価にしている。
    std::function<double(RobotContext&)> headingRad;

    UntilSpec untils[Step::kMaxGuards];
    int untilCount {0};

    IStepObserver* observers[Step::kMaxObservers];
    int observerCount {0};
};

}  // namespace kait
