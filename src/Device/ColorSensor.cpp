#include "ColorSensor.hpp"

namespace kait {

ColorSensor::ColorSensor() : colorSensor_(EPort::PORT_E) {}

void ColorSensor::getRGB(RGB& rgb) {
    // not impl yet
}

void ColorSensor::getColor(HSV& hsv) {
    // not impl yet(No need to impl?)
}

void ColorSensor::getHSV(HSV& hsv) {
    // not impl yet
    colorSensor_.getHSV(hsv);
}

int32_t ColorSensor::getReflection() {
    // not impl yet
    // return 50;
    return colorSensor_.getReflection();
}

}
