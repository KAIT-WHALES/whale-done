#pragma once
#include <libcpp/spike/Button.h>

namespace kait {

class Button {
public:
    Button() : button_() {}

    bool isLeftPressed() const;

    bool isRightPressed() const;

    bool isCenterPressed() const;
private:
    spikeapi::Button button_;
};

}
