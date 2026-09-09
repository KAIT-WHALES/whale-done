// 走る前の準備。ハブのボタンで操作し、経過はBluetoothシリアルへ出す。
//
//   1. Bluetoothがつながるまで待つ
//   2. 左/右ボタンでコースを選び、センターボタンで確定する
//   3. 黒の上で左ボタン→右ボタンで黒の明るさを測る（白も同じ）
//   4. 黒と白の中間を targetBrightness にする
#include "Calibration.hpp"

#include "Robot.hpp"

#include <serial/newlib.h>
#include <serial/serial.h>
#include <syssvc/serial.h>

namespace kait {

namespace {

void connectBluetooth() {
  if (robot().log != nullptr) {
    return;
  }
  while (true) {
    if (serial_opn_por(SIO_BLUETOOTH_PORTID) == E_OK &&
        serial_open_newlib_file(SIO_BLUETOOTH_PORTID) != nullptr) {
      robot().log = serial_open_newlib_file(SIO_BLUETOOTH_PORTID);
      return;
    }
    dly_tsk(10);
  }
}

// ボタンから指が離れるまで待つ（1回の押下を2回数えないため）
void waitRelease() {
  while (robot().button.isLeftPressed() || robot().button.isRightPressed() ||
         robot().button.isCenterPressed()) {
    dly_tsk(10);
  }
}

void selectCourse() {
  robot().print("コースを選択してください（左/右ボタンで選び、センターボタンで確定）。\n");
  robot().display.showChar(robot().leftCourse ? 'L' : 'R');

  while (true) {
    if (robot().button.isLeftPressed() && !robot().leftCourse) {
      waitRelease();
      robot().leftCourse = true;
      robot().print("左コースを選択しました。\n");
      robot().display.showChar('L');
    }
    if (robot().button.isRightPressed() && robot().leftCourse) {
      waitRelease();
      robot().leftCourse = false;
      robot().print("右コースを選択しました。\n");
      robot().display.showChar('R');
    }
    if (robot().button.isCenterPressed()) {
      waitRelease();
      return;
    }
    dly_tsk(10);
  }
}

// センサを置いた場所の明るさを測る。左ボタンで測定開始、右ボタンで確定。
int measureBrightness(char mark, const char* name) {
  bool measuring = false;
  int brightness = 0;

  robot().display.showChar(mark);
  robot().print("%sの上にセンサを置いてください（左ボタンで測定、右ボタンで確定）。\n", name);

  while (true) {
    if (robot().button.isLeftPressed()) {
      measuring = true;
    }
    if (measuring) {
      brightness = robot().color.getReflection();
      robot().display.showNumber(brightness);
      if (robot().button.isRightPressed()) {
        robot().print("%sの明るさ: %d\n", name, brightness);
        return brightness;
      }
    }
    dly_tsk(10);
  }
}

}  // namespace

void calibrate() {
  robot().display.showChar('S');  // Serial
  connectBluetooth();

  selectCourse();

  robot().display.scrollText("MS", 100);  // Measuring Start
  robot().blackBrightness = measureBrightness('B', "黒ライン");
  robot().whiteBrightness = measureBrightness('W', "白い床");
  robot().targetBrightness = (robot().blackBrightness + robot().whiteBrightness) / 2;
  robot().display.scrollText("ME", 100);  // Measuring End

  robot().print("キャリブレーション完了。目標の明るさ: %d\n", robot().targetBrightness);
}

}  // namespace kait
