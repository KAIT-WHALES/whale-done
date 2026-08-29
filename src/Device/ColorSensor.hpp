#pragma once
#include <libcpp/spike/ColorSensor.h>
#include <cstdint>

namespace kait {

class ColorSensor {
public:
    using RGB = spikeapi::ColorSensor::RGB;
    using HSV = spikeapi::ColorSensor::HSV;

    ColorSensor();
    void getRGB(RGB& rgb);
    void getColor(HSV& hsv);
    void getHSV(HSV& hsv);
    int32_t getReflection();
private:
    spikeapi::ColorSensor colorSensor_;
};

}
