#include "Keyboard.hpp"

// Bluetoothシリアルは TOPPERS のシリアルドライバが持っている（開くのは src/Calibration.cpp）。
// syssvc/serial.h は TOPPERS の型（ER / ID / uint_t）を使うので、kernel.h を先に入れる。
#include <kernel.h>
#include <serial/serial.h>
#include <syssvc/serial.h>

namespace kait {

char Keyboard::readKey() {
  // serial_rea_dat は1文字来るまで待つので、直に呼ぶと周期タスクが止まる。
  // 先に受信バッファの中身の数を見て、溜まっているときだけ読む。
  T_SERIAL_RPOR port {};
  if (serial_ref_por(SIO_BLUETOOTH_PORTID, &port) != E_OK || port.reacnt == 0) {
    return 0;
  }
  char key = 0;
  if (serial_rea_dat(SIO_BLUETOOTH_PORTID, &key, 1) < 1) {
    return 0;
  }
  return key;
}

}  // namespace kait
