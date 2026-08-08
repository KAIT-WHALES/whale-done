#pragma once
#include <libcpp/spike/Button.h>

namespace kait {

class Button {
public:
    Button() : button_() {}

    bool isLeftPressed() { return button_.isLeftPressed(); }

    bool isRightPressed() { return button_.isRightPressed(); }

    bool isCenterPressed() { return button_.isCenterPressed(); }
private:
    spikeapi::Button button_;
};

}
