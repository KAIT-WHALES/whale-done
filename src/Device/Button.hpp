#pragma once
#include <libcpp/spike/Button.h>

namespace kait {

class Button {
public:
    Button() : button_() {}

    bool isLeftPressed();

    bool isRightPressed();

    bool isCenterPressed();
private:
    spikeapi::Button button_;
};

}
