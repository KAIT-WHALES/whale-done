// 偽の spikeapi::ForceSensor。スタート待ちで止まらないよう、いつも押されている。
#pragma once
#include "../../sim_api.h"

extern "C++" {
namespace spikeapi {

class ForceSensor {
 public:
  explicit ForceSensor(EPort) {}
  bool isPressed(float = 0.0f) { return true; }
  bool isTouched() { return true; }
};

}  // namespace spikeapi
}
