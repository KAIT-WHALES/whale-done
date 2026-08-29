#include "Display.hpp"

namespace kait {

void Display::showChar(const char c) {
    display_.showChar(c);
}

void Display::showNumber(int num) {
    display_.showNumber(num);
}

void Display::scrollText(const char* text, int delayMs) {
    display_.scrollText(text, delayMs);
}

}
