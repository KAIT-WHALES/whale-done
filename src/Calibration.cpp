// 走る前の準備。ハブのボタンで操作し、経過はBluetoothシリアルへ出す。
//
//   1. Bluetoothがつながるまで待つ
//   2. 左/右ボタンでコースを選び、センターボタンで確定する
//   3. 黒の上で左ボタン→右ボタンで黒の明るさを測る（白も同じ）
//   4. 黒と白の中間を targetBrightness にする
//   5. 青ライン直上でHSVを測り、コードに書いた境目の値と合わせて青の判定窓にする
#include "Calibration.hpp"

#include "Robot.hpp"

#include <algorithm>

#include <serial/newlib.h>
#include <serial/serial.h>
#include <syssvc/serial.h>

namespace kait {

namespace {

// ══ 実機で合わせる値 ═══════════════════════════════════════════════
// 青と白の境目の見え方（5.測定）。以前は起動のたびに実測していたが、
// センサを境目に半分ずつかける置き方が毎回ばらついて再現しないため、
// 一度実機で確かめた値をここに固定で書く。ずれていたらこの3つを直す。
constexpr int kBlueEdgeHue = 205;
constexpr int kBlueEdgeSat = 45;
constexpr int kBlueEdgeVal = 60;
// 青の判定窓（5.測定）。青ライン直上の実測値と上の境目の値の範囲に、これだけ余裕を足す。
constexpr int kBlueHueMargin = 3;
constexpr int kBlueSatMargin = 5;
constexpr int kBlueValMargin = 5;
// ═════════════════════════════════════════════════════════════════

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

// センサを置いた場所のHSVを測る。左ボタンで測定開始、右ボタンで確定。
ColorSensor::HSV measureHsv(char mark, const char* name) {
  bool measuring = false;
  ColorSensor::HSV hsv {};

  robot().display.showChar(mark);
  robot().print("%sにセンサを置いてください（左ボタンで測定、右ボタンで確定）。\n", name);

  while (true) {
    if (robot().button.isLeftPressed()) {
      measuring = true;
    }
    if (measuring) {
      robot().color.getHSV(hsv);
      robot().display.showNumber(hsv.h);
      if (robot().button.isRightPressed()) {
        robot().print("%s: h=%d s=%d v=%d\n", name, hsv.h, hsv.s, hsv.v);
        return hsv;
      }
    }
    dly_tsk(10);
  }
}

// 青の判定窓を作る。青ライン直上でじっと止めたときの見え方と、ライントレース中に
// 白との境目を横切るときの見え方はけっこう違うらしく、直上だけを窓にすると境目の色を
// 誤検知（または未検知）しやすい。境目は毎回測っても置き方でばらつくので測らず、
// 直上の実測値と、コードに書いた境目の値（kBlueEdge*）の範囲を窓にする。
BlueWindow measureBlueWindow() {
  const ColorSensor::HSV onLine = measureHsv('C', "青ラインの真上");

  BlueWindow window;
  window.valid = true;
  window.hueMin = std::min<int>(onLine.h, kBlueEdgeHue) - kBlueHueMargin;
  window.hueMax = std::max<int>(onLine.h, kBlueEdgeHue) + kBlueHueMargin;
  window.satMin = std::max(0, std::min<int>(onLine.s, kBlueEdgeSat) - kBlueSatMargin);
  window.satMax = std::max<int>(onLine.s, kBlueEdgeSat) + kBlueSatMargin;
  window.valMin = std::max(0, std::min<int>(onLine.v, kBlueEdgeVal) - kBlueValMargin);
  window.valMax = std::max<int>(onLine.v, kBlueEdgeVal) + kBlueValMargin;
  robot().print("青の判定窓: 色相[%d,%d] 彩度[%d,%d] 明度[%d,%d]\n", window.hueMin, window.hueMax,
                window.satMin, window.satMax, window.valMin, window.valMax);
  return window;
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
  robot().blueWindow = measureBlueWindow();
  robot().display.scrollText("ME", 100);  // Measuring End

  robot().print("キャリブレーション完了。目標の明るさ: %d\n", robot().targetBrightness);
}

}  // namespace kait
