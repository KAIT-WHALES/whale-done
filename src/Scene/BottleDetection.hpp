#pragma once
#include <cstddef>
#include <cstdint>

namespace kait {

// ボトル探索シーンと接近シーンの間で共有する検知結果。
// SumoScenarioが所有し、各シーンへ参照で渡す。
// 公開フィールドは持たず、メソッド経由でのみ更新する。
class BottleDetection {
public:
    // 全状態を初期化する（SumoScenario::onEnter と BottlePositionCalculator::reset が呼ぶ）
    void reset();

    // 計測結果の途中経過／最終結果を保存する（BottlePositionCalculator が呼ぶ）
    void setEstimate(size_t observationCount,
                     double averageDistanceMm,
                     double averageHeadingRad,
                     double bottleOdomX,
                     double bottleOdomY);

    // 最終的な検知確定（2回目の探索完了後に finalize() が呼ぶ）
    void setFound(bool found);

    // フォーク走査シーンが処理を引き受けたことを記録する
    void markHandled();

    bool found() const { return found_; }
    bool handled() const { return handled_; }

    size_t observationCount() const { return observationCount_; }
    double averageDistanceMm() const { return averageDistanceMm_; }
    double averageHeadingRad() const { return averageHeadingRad_; }
    double bottleOdomX() const { return bottleOdomX_; }
    double bottleOdomY() const { return bottleOdomY_; }

private:
    bool found_ {false};
    bool handled_ {false};

    size_t observationCount_ {0};
    double averageDistanceMm_ {0.0};
    double averageHeadingRad_ {0.0};
    double bottleOdomX_ {0.0};
    double bottleOdomY_ {0.0};
};

}  // namespace kait