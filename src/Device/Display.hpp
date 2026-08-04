#pragma once
#include <libcpp/spike/Display.h>

namespace kait {

class Display {
public:
    Display() : display_() {}
    void showChar(char c) { display_.showChar(c); }
    void showNumber(int num) { display_.showNumber(num); }
    void scrollText(const char* text, int delayMs) { display_.scrollText(text, delayMs); }
private:
    spikeapi::Display display_;
};

}
