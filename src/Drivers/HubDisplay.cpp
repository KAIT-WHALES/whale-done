#include <algorithm>
#include "HubDisplay.hpp"

namespace kait {

HubDisplay::HubDisplay() 
    : display_() {}

void HubDisplay::displayChar(char c) {
    display_.showChar(c);
}

void HubDisplay::displayNum(int num) {
    const int safeNum = std::max(-99, std::min(99, num));
    display_.showNumber(static_cast<int8_t>(safeNum));
}

void HubDisplay::displayScrollText(const char* text, uint32_t delayMs) {
    display_.scrollText(text, delayMs);
}

}
