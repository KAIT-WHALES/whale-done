#include "BottleDetection.hpp"

namespace kait {

void BottleDetection::reset() {
    found_ = false;
}

void BottleDetection::setFound(bool found) {
    found_ = found;
}

}  // namespace kait
