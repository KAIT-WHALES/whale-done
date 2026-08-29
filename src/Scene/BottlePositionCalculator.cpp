#include "BottlePositionCalculator.hpp"
#include <cmath>

namespace kait {

BottlePositionCalculator::BottlePositionCalculator(BottleDetection& detection)
    : detection_(detection) {}

void BottlePositionCalculator::measure(RobotContext& ctx) {
    ++latest_.sequence;
    latest_.distanceMm = ctx.device.ultrasonicSensor.getDistance();

    const auto& pos = ctx.odometry.getPosition();
    latest_.headingRad = pos.heading;
    latest_.robotX = pos.x;
    latest_.robotY = pos.y;

    latest_.valid = latest_.distanceMm > 0;
}

void BottlePositionCalculator::saveLatestMeasurement() {
    if (!latest_.valid) {
        return;
    }
    observations_.push_back(latest_);
    updateDetectionEstimate();
}

const BottleObservation& BottlePositionCalculator::latestObservation() const {
    return latest_;
}

size_t BottlePositionCalculator::observationCount() const {
    return observations_.size();
}

double BottlePositionCalculator::averageDistanceMm() const {
    if (observations_.empty()) {
        return -1.0;
    }
    double sum = 0.0;
    for (const auto& o : observations_) {
        sum += static_cast<double>(o.distanceMm);
    }
    return sum / static_cast<double>(observations_.size());
}

double BottlePositionCalculator::averageHeadingRad() const {
    if (observations_.empty()) {
        return 0.0;
    }
    double sumCos = 0.0, sumSin = 0.0;
    for (const auto& o : observations_) {
        sumCos += std::cos(o.headingRad);
        sumSin += std::sin(o.headingRad);
    }
    return std::atan2(sumSin, sumCos);
}

void BottlePositionCalculator::bottlePosition(double& outX, double& outY) const {
    outX = 0.0;
    outY = 0.0;
    if (observations_.empty()) {
        return;
    }

    double sumX = 0.0, sumY = 0.0;
    for (const auto& o : observations_) {
        // 各観測のボトル絶対座標を先に計算 → 平均（座標平均）
        sumX += o.robotX + static_cast<double>(o.distanceMm) * std::cos(o.headingRad);
        sumY += o.robotY + static_cast<double>(o.distanceMm) * std::sin(o.headingRad);
    }
    const double n = static_cast<double>(observations_.size());
    outX = sumX / n;
    outY = sumY / n;
}

void BottlePositionCalculator::finalize() {
    const bool found = !observations_.empty();
    double bx = 0.0, by = 0.0;
    bottlePosition(bx, by);

    detection_.setEstimate(
        observationCount(),
        averageDistanceMm(),
        averageHeadingRad(),
        bx,
        by);
    detection_.setFound(found);
}

void BottlePositionCalculator::reset() {
    observations_.clear();
    latest_ = BottleObservation{};
    detection_.reset();
}

void BottlePositionCalculator::updateDetectionEstimate() {
    double bx = 0.0, by = 0.0;
    bottlePosition(bx, by);
    detection_.setEstimate(
        observationCount(),
        averageDistanceMm(),
        averageHeadingRad(),
        bx,
        by);
}

}  // namespace kait