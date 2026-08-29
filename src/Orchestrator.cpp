#include "Orchestrator.hpp"
#include "Context.hpp"
#include "Scenario/SampleScenario.hpp"
#include "Scenario/SumoScenario.hpp"
#include "Calculation/utility.hpp"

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

  fprintf(ctx.device.fp, "キャリブレーション完了\n");
}

void Orchestrator::update(RobotContext& ctx) {
  // 経過時間を更新する
  ctx.elapsedSec = ctx.device.clock.now();
  // 自己位置推定を毎tick更新する
  int32_t leftEncoder = ctx.device.motor.getLeftEncoder();
  int32_t rightEncoder = ctx.device.motor.getRightEncoder();
  // IMU (hub_imu_get_heading) は方位角を「度」で返すため、
  // Odometry へ渡す前に必ずラジアンへ変換する。
  double headingDeg = static_cast<double>(ctx.device.gyroSensor.getHeading());
  double headingRad = utility::degToRad(headingDeg);
  if (ctx.calibration.invertGyroHeading) {
    headingRad = -headingRad;
  }
  ctx.odometry.update(leftEncoder, rightEncoder, headingRad);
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

void Orchestrator::setUpScenario(RobotContext& ctx) {
    // シナリオの組み立て
    scenarioRunner_.reset(ctx);
    scenarioRunner_.addScenario(std::make_unique<SumoScenario>());
    scenarioRunner_.start(ctx);
}

} // namespace kait
