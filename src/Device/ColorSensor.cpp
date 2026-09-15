#include "ColorSensor.hpp"

namespace kait {

ColorSensor::ColorSensor() : colorSensor_(EPort::PORT_E) {}

void ColorSensor::getRGB(RGB& rgb) {
    colorSensor_.getRGB(rgb);
}

void ColorSensor::getColor(HSV& hsv) {
    colorSensor_.getColor(hsv);
}

void ColorSensor::getHSV(HSV& hsv) {
    colorSensor_.getHSV(hsv);
}

int32_t ColorSensor::getReflection() {
    return colorSensor_.getReflection();
}

int32_t ColorSensor::getAmbient() {
    return colorSensor_.getAmbient();
}

void ColorSensor::setDetectableColors(const HSV* colors, int32_t size) {
    if (colors == nullptr || size < 1) {
        return;
    }
    if (size > kMaxDetectableColors) {
        size = kMaxDetectableColors;
    }
    // SPIKE-RT の API は pup_color_hsv_t の配列を受け取り、内部の
    // 配列へコピーする。レイアウトは HSV と同じだが型が違うので詰め替える。
    pup_color_hsv_t buffer[kMaxDetectableColors];
    for (int32_t i = 0; i < size; ++i) {
        buffer[i].h = colors[i].h;
        buffer[i].s = colors[i].s;
        buffer[i].v = colors[i].v;
    }
    colorSensor_.setDetectableColors(size, buffer);
}

}
