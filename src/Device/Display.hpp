#pragma once
#include <libcpp/spike/Display.h>

namespace kait {

class Display {
public:
    Display() : display_() {}
    void showChar(char c) const; 
    void showNumber(int num) const;
    void scrollText(const char* text, int delayMs) const;
private:
    spikeapi::Display display_;
};

}
