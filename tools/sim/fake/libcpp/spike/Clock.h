// 偽の spikeapi::Clock。シミュレータの時刻（マイクロ秒）を返す。
#pragma once
#include "../../sim_api.h"

extern "C++" {
namespace spikeapi {

class Clock {
 public:
  uint64_t now() const { return sim::nowUs(); }
  void reset() { sim::resetClock(); }
  void sleep(uint64_t) {}
  void wait(uint64_t) {}
};

}  // namespace spikeapi
}
