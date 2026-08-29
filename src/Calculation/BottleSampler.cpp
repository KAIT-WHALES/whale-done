#include "BottleSampler.hpp"
#include "../Context.hpp"
#include <algorithm>

namespace kait {

BottleSampler::BottleSampler(int32_t detectionThresholdMm)
    : thresholdMm_(detectionThresholdMm),
      sampleWriteIndex_(0),
      sampleCount_(0),
      latestDistanceMm_(-1),
      found_(false),
      detectedHeadingRad_(0.0),
      detectedDistanceMm_(-1) {}

void BottleSampler::observe(RobotContext& ctx) {
    latestDistanceMm_ = ctx.device.ultrasonicSensor.getDistance();
    if (latestDistanceMm_ <= 0) {
        // 無効な計測値はサンプル窓へ積まない
        return;
    }
    samples_[sampleWriteIndex_ % kMaxSamples] = latestDistanceMm_;
    ++sampleWriteIndex_;
    if (sampleCount_ < kMaxSamples) {
        ++sampleCount_;
    }
}

void BottleSampler::resetObservation() {
    sampleWriteIndex_ = 0;
    sampleCount_ = 0;
    latestDistanceMm_ = -1;
}

int32_t BottleSampler::latestDistanceMm() const {
    return latestDistanceMm_;
}

int BottleSampler::hitCount() const {
    int count = 0;
    for (int i = 0; i < sampleCount_; ++i) {
        if (samples_[i] <= thresholdMm_) {
            ++count;
        }
    }
    return count;
}

int BottleSampler::sampleCount() const {
    return sampleCount_;
}

void BottleSampler::commitDetection(RobotContext& ctx) {
    int32_t hits[kMaxSamples];
    int hitN = 0;
    for (int i = 0; i < sampleCount_; ++i) {
        if (samples_[i] <= thresholdMm_) {
            hits[hitN++] = samples_[i];
        }
    }
    if (hitN == 0) {
        return;
    }
    std::sort(hits, hits + hitN);
    detectedDistanceMm_ = hits[hitN / 2];
    detectedHeadingRad_ = ctx.odometry.getPosition().heading;
    found_ = true;
}

bool BottleSampler::found() const {
    return found_;
}

double BottleSampler::detectedHeadingRad() const {
    return detectedHeadingRad_;
}

int32_t BottleSampler::detectedDistanceMm() const {
    return detectedDistanceMm_;
}

void BottleSampler::reset() {
    resetObservation();
    found_ = false;
    detectedHeadingRad_ = 0.0;
    detectedDistanceMm_ = -1;
}

}  // namespace kait
