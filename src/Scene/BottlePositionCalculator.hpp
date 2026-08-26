#pragma once
#include "../Context.hpp"
#include "BottleObservation.hpp"
#include "BottleDetection.hpp"
#include <cstdint>
#include <vector>

namespace kait {

// 超音波センサーに唯一アクセスするクラス。
// IJudgement を継承しない（センサー取得と判定は別責務）。
class BottlePositionCalculator : public IBottleObservationSource {
public:
    explicit BottlePositionCalculator(BottleDetection& detection);

    // 超音波センサーを読み、最新値だけ更新する（唯一のセンサーアクセス箇所）。
    void measure(RobotContext& ctx);

    // 判定成立後、最新計測値を観測結果として保存する。
    // 保存時に平均・座標を再計算し、BottleDetection へ途中経過を反映する。
    void saveLatestMeasurement();

    const BottleObservation& latestObservation() const override;

    size_t observationCount() const;

    double averageDistanceMm() const;
    double averageHeadingRad() const;

    void bottlePosition(double& outX, double& outY) const;

    // 2回目の探索完了後に最終確定する。
    // observationCount() >= 1 なら found = true、0 なら false。
    void finalize();

    // 全観測をクリアし、BottleDetection を初期状態に戻す。
    // SumoScenario::onEnter でのみ呼ぶ（各探索シーンの onEnter では呼ばない）。
    void reset();

private:
    std::vector<BottleObservation> observations_;
    BottleObservation latest_;
    BottleDetection& detection_;

    // observations_ の内容から平均を計算し、detection_ に途中経過を書き戻す
    void updateDetectionEstimate();
};

}  // namespace kait