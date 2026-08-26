#include "BottleDetection.hpp"

namespace kait {

void BottleDetection::reset() {
    found_ = false;
    handled_ = false;
    observationCount_ = 0;
    averageDistanceMm_ = 0.0;
    averageHeadingRad_ = 0.0;
    bottleOdomX_ = 0.0;
    bottleOdomY_ = 0.0;
}

void BottleDetection::setEstimate(size_t observationCount,
                                  double averageDistanceMm,
                                  double averageHeadingRad,
                                  double bottleOdomX,
                                  double bottleOdomY) {
    observationCount_ = observationCount;
    averageDistanceMm_ = averageDistanceMm;
    averageHeadingRad_ = averageHeadingRad;
    bottleOdomX_ = bottleOdomX;
    bottleOdomY_ = bottleOdomY;
}

void BottleDetection::setFound(bool found) {
    found_ = found;
}

void BottleDetection::markHandled() {
    handled_ = true;
}

}  // namespace kait