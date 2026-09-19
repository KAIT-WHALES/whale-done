// 走る前の準備。ハブのボタンで操作し、経過はBluetoothシリアルへ出す。
//
//   1. Bluetoothがつながるまで待つ
//   2. 左/右ボタンでコースを選び、センターボタンで確定する
//   3. 黒の上で左ボタン→右ボタンで黒の明るさを測る（白も同じ）
//   4. 黒と白の中間を targetBrightness にする
//   5. 青ライン直上と、白との境目の2点でHSVを測り、青の判定窓にする
#include "Calibration.hpp"

#include "Robot.hpp"

#include <algorithm>

#include <serial/newlib.h>
#include <serial/serial.h>
#include <syssvc/serial.h>

namespace kait {

namespace {

// ══ 実機で合わせる値 ═══════════════════════════════════════════════
// キャリブレーションで「固定値」を選んだときに使う値。
// 実機で測定した値に合わせて変更する。
constexpr int kFixedBlackBrightness = 0;
constexpr int kFixedWhiteBrightness = 60;

// 青の判定窓（5.測定）。2点の実測値の範囲に、これだけ余裕を足す。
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
      robot().print(
          "コース選択確定: %sコース\n",
          robot().leftCourse ? "L" : "R");
      return;
    }
    dly_tsk(10);
  }
}

// 各項目を測定するか、固定値を使うか選ぶ。
// 左ボタン:測定、右ボタン:固定値、中央ボタン:決定。
bool selectMeasurementMode(char mark, const char* name) {
  bool measure = false;

  robot().display.showChar(mark);
  robot().print(
      "\n=== %s ===\n"
      "操作: [左]測定  [右]固定値  [中央]決定\n",
      name);

  while (true) {
    if (robot().button.isLeftPressed()) {
      waitRelease();
      measure = true;
      robot().print("選択: 測定\n");
    }
    if (robot().button.isRightPressed()) {
      waitRelease();
      measure = false;
      robot().print("選択: 固定値\n");
    }
    if (robot().button.isCenterPressed()) {
      waitRelease();
      return measure;
    }
    dly_tsk(10);
  }
}

// センサを置いた場所の明るさを測る。呼び出し時に測定を開始し、中央ボタンで確定。
int measureBrightness(char mark, const char* name) {
  int brightness = 0;

  robot().display.showChar(mark);
  robot().print("%sの上にセンサを置いてください。測定中です（中央ボタンで確定）。\n", name);

  while (true) {
    brightness = robot().color.getReflection();
    robot().display.showNumber(brightness);
    if (robot().button.isCenterPressed()) {
      waitRelease();
      robot().print(
          "\n--- 測定結果: %s ---\n"
          "反射光 = %d\n"
          "--------------------\n",
          name, brightness);
      return brightness;
    }
    dly_tsk(10);
  }
}

// センサを置いた場所のHSVを測る。呼び出し時に測定を開始し、中央ボタンで確定。
ColorSensor::HSV measureHsv(char mark, const char* name) {
  ColorSensor::HSV hsv {};

  robot().display.showChar(mark);
  robot().print("%sにセンサを置いてください。測定中です（中央ボタンで確定）。\n", name);

  while (true) {
    robot().color.getHSV(hsv);
    robot().display.showNumber(hsv.h);
    if (robot().button.isCenterPressed()) {
      waitRelease();
      robot().print(
          "\n--- 測定結果: %s ---\n"
          "H = %d\n"
          "S = %d\n"
          "V = %d\n"
          "--------------------\n",
          name, hsv.h, hsv.s, hsv.v);
      return hsv;
    }
    dly_tsk(10);
  }
}

// 青の判定窓を作る。青ライン直上でじっと止めたときの見え方と、ライントレース中に
// 白との境目を横切るときの見え方はけっこう違うらしく、直上だけを測って窓にすると
// 境目の色を誤検知（または未検知）しやすい。そこで両方を実測し、その範囲を窓にする。
BlueWindow measureBlueWindow() {
  const ColorSensor::HSV onLine = measureHsv('1', "青ラインの真上");
  const ColorSensor::HSV onEdge = measureHsv('2', "青と白の境目（半分ずつかかる位置）");

  BlueWindow window;
  window.valid = true;
  window.hueMin = std::min<int>(onLine.h, onEdge.h) - kBlueHueMargin;
  window.hueMax = std::max<int>(onLine.h, onEdge.h) + kBlueHueMargin;
  window.satMin = std::max(0, std::min<int>(onLine.s, onEdge.s) - kBlueSatMargin);
  window.satMax = std::max<int>(onLine.s, onEdge.s) + kBlueSatMargin;
  window.valMin = std::max(0, std::min<int>(onLine.v, onEdge.v) - kBlueValMargin);
  window.valMax = std::max<int>(onLine.v, onEdge.v) + kBlueValMargin;
  robot().print("青の判定窓: 色相[%d,%d] 彩度[%d,%d] 明度[%d,%d]\n", window.hueMin, window.hueMax,
                window.satMin, window.satMax, window.valMin, window.valMax);
  return window;
}

}  // namespace

void calibrate() {
  robot().display.showChar('S');  // Serial
  connectBluetooth();

  selectCourse();

  // 色を測る前にアームを完全に下げ、カラーセンサを下向きの原点位置にする。
  // app.cppは基準版と同じままにし、最初のPlan更新時の再呼び出しはReady状態で即終了する。
  if (!robot().prepareForRun()) {
    robot().print("アーム原点合わせに失敗したため、キャリブレーションを中止します。\n");
    return;
  }

  robot().display.scrollText("MS", 100);  // Measuring Start

  // 黒の反射光: 固定値を選んだ場合は、実機調整値をそのまま使う。
  if (selectMeasurementMode('B', "黒ラインの反射光")) {
    robot().blackBrightness = measureBrightness('B', "黒ライン");
  } else {
    robot().blackBrightness = kFixedBlackBrightness;
    robot().print(
        "\n--- 使用する固定値: 黒ライン ---\n"
        "反射光 = %d\n"
        "--------------------------------\n",
        robot().blackBrightness);
  }

  // 白の反射光: 黒と同じように個別に選べる。
  if (selectMeasurementMode('W', "白い床の反射光")) {
    robot().whiteBrightness = measureBrightness('W', "白い床");
  } else {
    robot().whiteBrightness = kFixedWhiteBrightness;
    robot().print(
        "\n--- 使用する固定値: 白い床 ---\n"
        "反射光 = %d\n"
        "--------------------------------\n",
        robot().whiteBrightness);
  }

  robot().targetBrightness = (robot().blackBrightness + robot().whiteBrightness) / 2;

  // 青の判定窓: 固定値ではBlueWindowを無効にし、Color.hppの固定色相帯を使う。
  if (selectMeasurementMode('1', "青の判定窓")) {
    robot().blueWindow = measureBlueWindow();
  } else {
    robot().blueWindow = BlueWindow{};
    robot().print(
        "\n--- 使用する固定値: 青 ---\n"
        "色相範囲 = [%d, %d]\n"
        "--------------------------------\n",
        kBlueMinH, kBlueMaxH);
  }
  robot().display.scrollText("ME", 100);  // Measuring End

  robot().print("キャリブレーション完了。目標の明るさ: %d\n", robot().targetBrightness);
}

}  // namespace kait
