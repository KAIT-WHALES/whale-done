#pragma once
#include <libcpp/spike/Display.h>

namespace kait {

class Display {
public:
    Display() : display_() {}
    void showChar(const char c);
    void showNumber(const int num);
    void scrollText(const char* text, const int delayMs);
private:
    spikeapi::Display display_;
};

}
