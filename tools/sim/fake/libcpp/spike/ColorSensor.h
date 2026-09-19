// 偽の spikeapi::ColorSensor。読む値は tools/sim/World.cpp がコース画像から決める。
#pragma once
#include "../../sim_api.h"

extern "C++" {
namespace spikeapi {

class ColorSensor {
 public:
  struct RGB { uint16_t r, g, b; };
  struct HSV { uint16_t h; uint8_t s; uint8_t v; };

  explicit ColorSensor(EPort) {}
  void getRGB(RGB& rgb) { rgb = RGB{0, 0, 0}; }
  void getHSV(HSV& hsv, bool = true) { sim::hsv(hsv.h, hsv.s, hsv.v); }
  int32_t getReflection() { return sim::reflection(); }
};

}  // namespace spikeapi
}
