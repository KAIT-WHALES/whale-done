// 偽の spikeapi::Button。押されない（キャリブレーションはシミュレータが代わりにやる）。
#pragma once
#include "../../sim_api.h"

extern "C++" {
namespace spikeapi {

class Button {
 public:
  bool isLeftPressed() { return false; }
  bool isRightPressed() { return false; }
  bool isCenterPressed() { return false; }
};

}  // namespace spikeapi
}
