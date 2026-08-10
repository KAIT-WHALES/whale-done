#pragma once
#include <libcpp/spike/Clock.h>

namespace kait {

class Clock {
public:
    Clock() : clock_() {}
    double now() const;
    void reset() const;
private:
    spikeapi::Clock clock_;
};

}
