#pragma once
#include "IStepObserver.hpp"
#include <cstdint>

namespace kait {

// 距離センサに唯一アクセスする演算クラス。
// 「読む」責務（IStepObserver::observe）と「読んだ結果を蓄積・要約する」責務を持ち、
// 判定（BottleDetectionJudgement / SearchResultJudgement）はここへ問い合わせるだけの
// 副作用のない問い合わせにする。
//
// サンプル窓（observe()の蓄積先）はリングバッファで、直近 kMaxSamples 件だけを見る。
// resetObservation() はこの窓だけをクリアする（Step::begin()から呼ばれる。
// 停止区間＝Stepが切り替わるたびに窓を作り直す）。
// 一方 reset() は確定済みの検知結果まで含めて全消去する（探索セッション開始時に1回だけ呼ぶ）。
class BottleSampler : public IStepObserver {
public:
    static constexpr int kMaxSamples = 16;

    explicit BottleSampler(int32_t detectionThresholdMm);

    // IStepObserver
    void observe(RobotContext& ctx) override;
    void resetObservation() override;

    // 直近1回の計測値 [mm]（無効なら負値）
    int32_t latestDistanceMm() const;

    // サンプル窓のうち、検出距離閾値以内だった件数
    int hitCount() const;

    // サンプル窓に溜まっている件数
    int sampleCount() const;

    // サンプル窓のうち閾値以内だった値の中央値と、そのときの走行体方位を
    // 「発見したボトル」として確定する。閾値以内の値が1つもなければ何もしない。
    void commitDetection(RobotContext& ctx);

    bool found() const;
    double detectedHeadingRad() const;
    int32_t detectedDistanceMm() const;

    // 確定済みの検知結果も含めて全消去する（探索セッション開始時に呼ぶ）
    void reset();

private:
    int32_t thresholdMm_;

    int32_t samples_[kMaxSamples];
    int sampleWriteIndex_;
    int sampleCount_;

    int32_t latestDistanceMm_;

    bool found_;
    double detectedHeadingRad_;
    int32_t detectedDistanceMm_;
};

}  // namespace kait
