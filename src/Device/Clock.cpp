#include "Clock.hpp"

namespace kait {

double Clock::now() const {
    // not impl yet
    return clock_.now() / 1000000.0;
}

void Clock::reset() {
    // not imple yet
    clock_.reset();
}

}
