#pragma once
#include <cstdint>

namespace kait {

// 1 回分の計測結果。
// valid == false の観測も最新値として保持し、
// 前回の有効な観測結果を誤って再利用しない。
struct BottleObservation {
    uint64_t sequence {0};
    bool valid {false};

    int32_t distanceMm {-1};
    double headingRad {0.0};
    double robotX {0.0};
    double robotY {0.0};
};

// 最新の計測結果を提供するソースの抽象。
// BottleDetectionJudgement はこのインターフェースだけを参照する。
class IBottleObservationSource {
public:
    virtual ~IBottleObservationSource() = default;
    virtual const BottleObservation& latestObservation() const = 0;
};

}  // namespace kait