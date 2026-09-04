#include "Orchestrator.hpp"
#include "Context.hpp"
#include "Calculation/utility.hpp"
#include "Scenario/TrialRunCatalog.hpp"

#include <cstdio>
#include <serial/serial.h>
#include <serial/newlib.h>
#include <syssvc/serial.h>

namespace kait {

Orchestrator::Orchestrator() {}

void Orchestrator::prepare(RobotContext& ctx) {
  // シリアル通信の準備
  ctx.device.hubDisplay.showChar('S'); // Serial
  calibrateBluetooth(ctx);

  // コースの選択
  fprintf(ctx.device.fp, "コースを選択してください。\n");
  ctx.device.hubDisplay.showChar(ctx.calibration.isLeftCourse ? 'L' : 'R'); // 最初に設定しているコースを表示
  calibrateCourse(ctx);
  fprintf(ctx.device.fp, "%sコースを選択しました。\n", ctx.calibration.isLeftCourse ? "左" : "右");

  // 黒輝度と白輝度の測定
  ctx.device.hubDisplay.scrollText("MS", 100); // Mesuring Start
  fprintf(ctx.device.fp, "輝度測定を開始します。\n");
  calibrateBlackBrightness(ctx);
  fprintf(ctx.device.fp, "黒の輝度測定が終了しました。\n");
  fprintf(ctx.device.fp, "黒の輝度: %d\n", ctx.calibration.blackBrightness);
  calibrateWhiteBrightness(ctx);
  fprintf(ctx.device.fp, "白の輝度測定が終了しました。\n");
  fprintf(ctx.device.fp, "白の輝度: %d\n", ctx.calibration.whiteBrightness);
  // 目標輝度の計算
  int tempTargetBrightness = (ctx.calibration.blackBrightness + ctx.calibration.whiteBrightness) / 2;
  ctx.calibration.targetBrightness = tempTargetBrightness;
  fprintf(ctx.device.fp, "輝度のキャリブレーションが完了しました。\n");
  fprintf(ctx.device.fp, "目標輝度: %d\n", ctx.calibration.targetBrightness);
  ctx.device.hubDisplay.scrollText("ME", 100); // Mesuring End

  // 青マーカーの色を測る。シナリオの区切りが青の検知なので、
  // ここが会場照明に合っていないと切り替えが起きない
  calibrateBlueMarker(ctx);

  fprintf(ctx.device.fp, "キャリブレーション完了\n");

  // 試走会で走らせる項目（難所ごとのシナリオ）を選ぶ
  selectTrialRunItem(ctx);

  // ETラリーを走らせるなら、当日公開されたゲート配置を選ぶ
  if (trialRunItem_ == TrialRunItem::Rally || trialRunItem_ == TrialRunItem::FullCourse) {
    selectRallyGatePattern(ctx);
  }
}

void Orchestrator::update(RobotContext& ctx) {
  // 経過時間を更新する
  ctx.elapsedSec = ctx.device.clock.now();
  // 自己位置推定を毎tick更新する
  int32_t leftEncoder = ctx.device.motor.getLeftEncoder();
  int32_t rightEncoder = ctx.device.motor.getRightEncoder();
  // getHeading() は度を返す。Odometry も判定クラスもラジアンで扱うのでここで変換する
  double heading = utility::degToRad(static_cast<double>(ctx.device.gyroSensor.getHeading()));
  ctx.odometry.update(leftEncoder, rightEncoder, heading);
  scenarioRunner_.tick(ctx);
}

bool Orchestrator::isFinished() {
  return scenarioRunner_.finished();
}

void Orchestrator::calibrateBluetooth(RobotContext &ctx) {
  if (ctx.device.fp == nullptr) {
    while (1){
      if (serial_opn_por(SIO_BLUETOOTH_PORTID) == E_OK &&
          serial_open_newlib_file(SIO_BLUETOOTH_PORTID) != nullptr) 
      {
        ctx.device.fp = serial_open_newlib_file(SIO_BLUETOOTH_PORTID);
        break;
      }
      dly_tsk(10);
    }
  }
}

void Orchestrator::calibrateCourse(RobotContext& ctx) {
  // コース選択
  while (1) {
    if (ctx.device.hubButton.isLeftPressed() && !ctx.calibration.isLeftCourse) {
      while (ctx.device.hubButton.isLeftPressed()) {
        dly_tsk(10);
      }
      ctx.calibration.isLeftCourse = true;
      fprintf(ctx.device.fp, "左コースを選択しました。\n");
      ctx.device.hubDisplay.showChar('L'); // Left
    }
    if (ctx.device.hubButton.isRightPressed() && ctx.calibration.isLeftCourse) {
      while (ctx.device.hubButton.isRightPressed()) {
        dly_tsk(10);
      }
      ctx.calibration.isLeftCourse = false;
      fprintf(ctx.device.fp, "右コースを選択しました。\n");
      ctx.device.hubDisplay.showChar('R'); // Right
    }
    if (ctx.device.hubButton.isCenterPressed()) {
      while (ctx.device.hubButton.isCenterPressed()) {
        dly_tsk(10);
      }
      break;
    }
    dly_tsk(10);
  }
}

void Orchestrator::selectTrialRunItem(RobotContext& ctx) {
  // 試走会の項目選択。
  // 左ボタンで前へ、右ボタンで次へ、センターボタンで確定する。
  // ハブには選択番号(1〜6)を表示し、項目名はBluetoothへ出す。
  int index = toTrialRunIndex(trialRunItem_);

  fprintf(ctx.device.fp, "試走会で走らせる項目を選択してください。\n");
  fprintf(ctx.device.fp, "左ボタン:前へ / 右ボタン:次へ / センターボタン:確定\n");
  for (int i = 0; i < kTrialRunItemCount; ++i) {
    fprintf(ctx.device.fp, "  %d: %s\n", i + 1, trialRunItemName(toTrialRunItem(i)));
  }
  ctx.device.hubDisplay.showNumber(index + 1);
  fprintf(ctx.device.fp, "現在の選択: %d %s\n", index + 1,
          trialRunItemName(toTrialRunItem(index)));

  while (1) {
    if (ctx.device.hubButton.isLeftPressed()) {
      while (ctx.device.hubButton.isLeftPressed()) {
        dly_tsk(10);
      }
      // 先頭で前へ押したら末尾へ回り込む
      index = (index + kTrialRunItemCount - 1) % kTrialRunItemCount;
      ctx.device.hubDisplay.showNumber(index + 1);
      fprintf(ctx.device.fp, "現在の選択: %d %s\n", index + 1,
              trialRunItemName(toTrialRunItem(index)));
    }

    if (ctx.device.hubButton.isRightPressed()) {
      while (ctx.device.hubButton.isRightPressed()) {
        dly_tsk(10);
      }
      index = (index + 1) % kTrialRunItemCount;
      ctx.device.hubDisplay.showNumber(index + 1);
      fprintf(ctx.device.fp, "現在の選択: %d %s\n", index + 1,
              trialRunItemName(toTrialRunItem(index)));
    }

    if (ctx.device.hubButton.isCenterPressed()) {
      while (ctx.device.hubButton.isCenterPressed()) {
        dly_tsk(10);
      }
      break;
    }

    dly_tsk(10);
  }

  trialRunItem_ = toTrialRunItem(index);
  fprintf(ctx.device.fp, "%s を選択しました。\n", trialRunItemName(trialRunItem_));
}

void Orchestrator::selectRallyGatePattern(RobotContext& ctx) {
  // ETラリーのゲート配置の選択。
  // ゲート配置は大会当日の試走前に公開される（規約6.3.1）ので、
  // スタート前のここで人間がハブのボタンから当日の配置を指定する。
  // 左ボタンで前へ、右ボタンで次へ、センターボタンで確定する。
  int index = toRallyGatePatternIndex(rallyGatePattern_);

  fprintf(ctx.device.fp, "ETラリーのゲート配置を選択してください。\n");
  fprintf(ctx.device.fp, "左ボタン:前へ / 右ボタン:次へ / センターボタン:確定\n");
  for (int i = 0; i < kRallyGatePatternCount; ++i) {
    fprintf(ctx.device.fp, "  %d: %s\n", i + 1, rallyGatePatternName(toRallyGatePattern(i)));
  }
  ctx.device.hubDisplay.showChar(static_cast<char>('A' + index));
  fprintf(ctx.device.fp, "現在の選択: %s\n", rallyGatePatternName(toRallyGatePattern(index)));

  while (1) {
    if (ctx.device.hubButton.isLeftPressed()) {
      while (ctx.device.hubButton.isLeftPressed()) {
        dly_tsk(10);
      }
      index = (index + kRallyGatePatternCount - 1) % kRallyGatePatternCount;
      ctx.device.hubDisplay.showChar(static_cast<char>('A' + index));
      fprintf(ctx.device.fp, "現在の選択: %s\n", rallyGatePatternName(toRallyGatePattern(index)));
    }

    if (ctx.device.hubButton.isRightPressed()) {
      while (ctx.device.hubButton.isRightPressed()) {
        dly_tsk(10);
      }
      index = (index + 1) % kRallyGatePatternCount;
      ctx.device.hubDisplay.showChar(static_cast<char>('A' + index));
      fprintf(ctx.device.fp, "現在の選択: %s\n", rallyGatePatternName(toRallyGatePattern(index)));
    }

    if (ctx.device.hubButton.isCenterPressed()) {
      while (ctx.device.hubButton.isCenterPressed()) {
        dly_tsk(10);
      }
      break;
    }

    dly_tsk(10);
  }

  rallyGatePattern_ = toRallyGatePattern(index);
  fprintf(ctx.device.fp, "%s を選択しました。\n", rallyGatePatternName(rallyGatePattern_));
}

void Orchestrator::calibrateBlackBrightness(RobotContext& ctx) {
  // 黒ラインの輝度測定
  bool blackCalibrated = false;
  ctx.device.hubDisplay.showChar('B');
  fprintf(ctx.device.fp, "黒ラインの上にセンサを配置してください。\n");
  fprintf(ctx.device.fp, "左ボタンで黒の輝度を測定します(センターボタンで黒輝度を確定します)。\n");

  // 測定ループ
  while (1) {
    // 左ボタン押下待ち(測定開始待ち)
    if (ctx.device.hubButton.isLeftPressed() && !blackCalibrated) {
      blackCalibrated = true;
      fprintf(ctx.device.fp, "黒の輝度を測定中...\n");
    }

    // 左ボタンが押下されることで発火する
    if (blackCalibrated) {
      ctx.calibration.blackBrightness = ctx.device.colorSensor.getReflection();
      ctx.device.hubDisplay.showNumber(ctx.calibration.blackBrightness);
    }

    // 右ボタン押下待ち(測定終了待ち)
    if (ctx.device.hubButton.isRightPressed() && blackCalibrated) {
      break;
    }

    dly_tsk(10);
  }
}

void Orchestrator::calibrateWhiteBrightness(RobotContext& ctx) {
  // 白ラインの輝度測定
  bool whiteCalibrated = false;
  ctx.device.hubDisplay.showChar('W');
  fprintf(ctx.device.fp, "白ラインの上にセンサを配置してください。\n");
  fprintf(ctx.device.fp, "左ボタンで白の輝度を測定します(センターボタンで白輝度を確定します)。\n");

  // 測定ループ
  while (1) {
    // 左ボタン押下待ち(測定開始待ち)
    if (ctx.device.hubButton.isLeftPressed() && !whiteCalibrated) {
      whiteCalibrated = true;
      fprintf(ctx.device.fp, "白の輝度を測定中...\n");
    }

    // 左ボタンが押下されることで発火する
    if (whiteCalibrated) {
      ctx.calibration.whiteBrightness = ctx.device.colorSensor.getReflection();
      ctx.device.hubDisplay.showNumber(ctx.calibration.whiteBrightness);
    }

    // 右ボタン押下待ち(測定終了待ち)
    if (ctx.device.hubButton.isRightPressed() && whiteCalibrated) {
      break;
    }

    dly_tsk(10);
  }
}

void Orchestrator::calibrateBlueMarker(RobotContext& ctx) {
  // 青マーカーの上にセンサを置いて実測し、青の色相帯をその値の中心へ寄せる。
  // 操作は黒/白の輝度測定と同じ（左で測定開始、右で確定）。
  ctx.device.hubDisplay.showChar('C');  // Color
  fprintf(ctx.device.fp, "青マーカーの上にセンサを配置してください。\n");
  fprintf(ctx.device.fp, "左ボタンで測定を開始し、右ボタンで確定します。\n");

  bool measuring = false;
  long hueSum = 0;
  long saturationSum = 0;
  long valueSum = 0;
  long samples = 0;

  while (1) {
    if (ctx.device.hubButton.isLeftPressed() && !measuring) {
      measuring = true;
      fprintf(ctx.device.fp, "青を測定中...\n");
    }

    if (measuring) {
      ColorSensor::HSV hsv {};
      ctx.device.colorSensor.getHSV(hsv);
      hueSum += hsv.h;
      saturationSum += hsv.s;
      valueSum += hsv.v;
      ++samples;
      // 色相を表示して、狙った値が出ているか目で見て分かるようにする
      ctx.device.hubDisplay.showNumber(static_cast<int>(hsv.h % 100));
    }

    if (ctx.device.hubButton.isRightPressed() && measuring) {
      break;
    }

    dly_tsk(10);
  }

  if (samples == 0) {
    fprintf(ctx.device.fp, "青を測定できませんでした。既定値のまま進みます。\n");
    return;
  }

  const int32_t hue = static_cast<int32_t>(hueSum / samples);
  const int32_t saturation = static_cast<int32_t>(saturationSum / samples);
  const int32_t value = static_cast<int32_t>(valueSum / samples);

  ctx.calibration.measuredBlueHue = hue;
  ctx.calibration.measuredBlueSaturation = saturation;
  ctx.calibration.colorThresholds =
      calibrateBlueBand(ctx.calibration.colorThresholds, hue, saturation);
  ctx.calibration.blueCalibrated = true;

  fprintf(ctx.device.fp, "青の実測値: H=%ld S=%ld V=%ld（%ld回の平均）\n",
          static_cast<long>(hue), static_cast<long>(saturation),
          static_cast<long>(value), samples);
  fprintf(ctx.device.fp, "青とみなす色相の範囲: %ld〜%ld\n",
          static_cast<long>(ctx.calibration.colorThresholds.greenHueMax),
          static_cast<long>(ctx.calibration.colorThresholds.blueHueMax - 1));
  fprintf(ctx.device.fp, "無彩色とみなす彩度: %ld未満\n",
          static_cast<long>(ctx.calibration.colorThresholds.achromaticSaturation));

  // 測った値が本当に青と判定されるか、その場で確かめて伝える
  const CourseColor check =
      classifyHsv(hue, saturation, value, ctx.calibration.colorThresholds);
  if (check == CourseColor::Blue) {
    fprintf(ctx.device.fp, "測定した色は「青」と判定されます。\n");
  } else {
    fprintf(ctx.device.fp,
            "⚠ 測定した色が「%s」と判定されます。"
            "青マーカーの上に置けているか確認してください。\n",
            toColorName(check));
  }
}

void Orchestrator::setUpScenario(RobotContext& ctx) {
    // prepare()で選んだ試走会の項目に対応するシナリオを組み立てる
    scenarioRunner_.reset(ctx);
    addTrialRunScenarios(scenarioRunner_, trialRunItem_, rallyGatePattern_);
    scenarioRunner_.start(ctx);
    fprintf(ctx.device.fp, "[試走会] %s を実行します。\n", trialRunItemName(trialRunItem_));
}

} // namespace kait
