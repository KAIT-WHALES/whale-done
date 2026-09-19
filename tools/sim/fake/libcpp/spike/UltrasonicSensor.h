// 偽の spikeapi::UltrasonicSensor（DISTL）。TRAW と同じ値を返す。
#pragma once
#include "../../sim_api.h"

extern "C++" {
namespace spikeapi {

class UltrasonicSensor {
 public:
  explicit UltrasonicSensor(EPort) {}
  int32_t getDistance() { return static_cast<int32_t>(sim::sonarMm()); }
};

}  // namespace spikeapi
}
