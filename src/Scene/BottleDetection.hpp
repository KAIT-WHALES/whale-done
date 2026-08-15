#pragma once
#include <cstdint>

namespace kait {

// ボトル探索シーンと接近シーンの間で共有する検知結果。
// SumoScenarioが所有し、各シーンへ参照で渡す。
struct BottleDetection {
    bool found {false};

    // 検知時のソナー距離 [mm]
    int32_t distanceMm {0};

    // 検知時の走行体の状態
    double headingAtDetectionRad {0.0};
    double robotXAtDetection {0.0};
    double robotYAtDetection {0.0};

    // 検知情報から算出したボトルの絶対座標（オドメトリ座標系）[mm]
    double bottleOdomX {0.0};
    double bottleOdomY {0.0};
};

}  // namespace kait
