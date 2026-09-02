#include "TrawProbe.hpp"

#include "../Device/Display.hpp"
#include "../Device/UltrasonicSensor.hpp"

#include <libcpp/spike/Clock.h>

#include <cstdint>
#include <cstdio>
#include <serial/serial.h>
#include <serial/newlib.h>
#include <syssvc/serial.h>

namespace kait {

namespace {

// 読み取り周期[µs]。センサの実効更新周期を見たいので、制御周期(8ms)より短くしてある。
constexpr uint32_t kSamplePeriodUs = 5000;

// Bluetooth シリアルが開くまで待つ。Orchestrator::calibrateBluetooth と同じ手順。
FILE* openBluetoothSerial() {
    while (true) {
        if (serial_opn_por(SIO_BLUETOOTH_PORTID) == E_OK) {
            FILE* fp = serial_open_newlib_file(SIO_BLUETOOTH_PORTID);
            if (fp != nullptr) {
                return fp;
            }
        }
        dly_tsk(10 * 1000);  // 10ms
    }
}

}  // namespace

void runTrawProbe(UltrasonicSensor& sensor, Display& display) {
    display.showChar('T');  // TRAW 計測モードで起動した目印
    FILE* fp = openBluetoothSerial();

    fprintf(fp, "# TRAW probe: pup_device_get_values() の生値をそのまま出力する（単位変換なし）\n");
    fprintf(fp, "# invalid=%d は pbio エラー\n", static_cast<int>(UltrasonicSensor::kInvalidRawTime));
    fprintf(fp, "seq,us,traw\n");

    spikeapi::Clock clock;
    clock.reset();

    // 初回はモード切替に 50ms かかる。計測開始時刻はその後に合わせる。
    sensor.getRawTimeUs();
    clock.reset();

    for (unsigned int seq = 0;; ++seq) {
        const int32_t traw = sensor.getRawTimeUs();
        // 64bit の書式は newlib で落ちることがあるので 32bit に丸めて出す
        const unsigned int us = static_cast<unsigned int>(clock.now());
        fprintf(fp, "%u,%u,%d\n", seq, us, static_cast<int>(traw));
        dly_tsk(kSamplePeriodUs);
    }
}

}  // namespace kait
