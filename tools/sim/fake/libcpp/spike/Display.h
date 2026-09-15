// 偽の spikeapi::Display。何も表示しない。
#pragma once
#include "../../sim_api.h"

extern "C++" {
namespace spikeapi {

class Display {
 public:
  void showChar(char) {}
  void showNumber(int) {}
  void scrollText(const char*, int) {}
};

}  // namespace spikeapi
}
