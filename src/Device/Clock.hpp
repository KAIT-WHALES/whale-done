#pragma once
#include <libcpp/spike/Clock.h>

namespace kait {

class MockClock {
public:
    MockClock() = default;
    uint64_t now() { return 1000000;}
};

class Clock {
public:
    Clock() : clock_() {}
    uint64_t now() { return clock_.now(); }
    void reset() { clock_.reset(); }
private:
    spikeapi::Clock clock_;
};

}
