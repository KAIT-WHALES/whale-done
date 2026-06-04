#pragma once

#include "libcpp/spike/Display.h"

namespace kait {

class HubDisplay {
public:
    HubDisplay();
    void displayChar(char c);
    void displayNum(int num);
    void displayScrollText(const char* text, uint32_t delayMs);
private:
    spikeapi::Display display_;
};

}
