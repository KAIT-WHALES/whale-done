# 07. SPIKE-RT API リファレンス（抜粋）

`/home/aonuma/etrobo/spike-rt/drivers/include/` の実体ヘッダから抽出したもの。
公式リファレンス: https://spike-rt.github.io/spike-rt/en/html/index.html

C API（`spike/...`）と C++ ラッパ（`libcpp/spike/...`）の2系統がある。

---

## 7.1 ポートとデバイス

```c
#include <spike/pup/motor.h>
#include <spike/pup/colorsensor.h>
#include <spike/pup/forcesensor.h>
#include <spike/pup/ultrasonicsensor.h>
#include <spike/hub/display.h>
#include <spike/hub/imu.h>
#include <spike/hub/button.h>
#include <spike/hub/speaker.h>
#include <spike/hub/light.h>
#include <spike/hub/battery.h>
#include <spike/hub/bluetooth.h>
#include <spike/hub/system.h>
```

ポートIDは `pbio_port_id_t`: `PBIO_PORT_ID_A` 〜 `PBIO_PORT_ID_F`。

本リポジトリの自作アプリで使っているポート割当（走行体規定書で要確認）:

| デバイス | ポート |
|---|---|
| 右モータ | A |
| 左モータ | B（反転） |
| フォースセンサー | D |
| カラーセンサー | E |

---

## 7.2 モーター（`spike/pup/motor.h`）

```c
typedef pbio_servo_t pup_motor_t;
typedef enum {
    PUP_DIRECTION_CLOCKWISE,           /* 正方向 = 時計回り */
    PUP_DIRECTION_COUNTERCLOCKWISE,    /* 正方向 = 反時計回り */
} pup_direction_t;

pup_motor_t  *pup_motor_get_device(pbio_port_id_t port);
pbio_error_t  pup_motor_setup(pup_motor_t *motor, pup_direction_t positive_direction, bool reset_count);

pbio_error_t  pup_motor_reset_count(pup_motor_t *motor);
int32_t       pup_motor_get_count(pup_motor_t *motor);       /* エンコーダ角 [deg] */
int32_t       pup_motor_get_speed(pup_motor_t *motor);       /* [deg/s] */
pbio_error_t  pup_motor_set_speed(pup_motor_t *motor, int speed);
int32_t       pup_motor_get_power(pup_motor_t *motor);       /* PWM相当 */
pbio_error_t  pup_motor_set_power(pup_motor_t *motor, int power);

pbio_error_t  pup_motor_stop(pup_motor_t *motor);            /* 惰性停止（コースト） */
pbio_error_t  pup_motor_brake(pup_motor_t *motor);           /* 制動停止 */
pbio_error_t  pup_motor_hold(pup_motor_t *motor);            /* 位置保持 */
bool          pup_motor_is_stalled(pup_motor_t *motor);

int32_t       pup_motor_set_duty_limit(pup_motor_t *motor, int duty_limit);  /* 旧値を返す */
void          pup_motor_restore_duty_limit(pup_motor_t *motor, int old_value);
```

> **競技規約 5.11 の「完全停止」**は「SPIKEハブに直接接続されている全モータが
> **停止または保持状態を継続**」なので、`stop()` / `brake()` / `hold()` のいずれでも条件を満たす。
> ただしフィニッシュ判定（3秒）中に動くと不成立なので、**`hold()` か `brake()` が安全**。

> **フライングスタート（5.10）**は「モータを動かして移動した場合」に成立。
> スタート合図前に `hold()` でアームを保持するのは「移動」ではないが、
> ガタつきで車体が動かないよう注意する。

### C++ ラッパ（`libcpp/spike/Motor.h`）

```cpp
class Motor {
public:
  enum class EDirection { ... };
  Motor(EPort port, EDirection direction, bool reset_count = true);
  void    resetCount();
  int32_t getCount();
  int32_t getSpeed();
  void    setSpeed(int speed);
  int32_t getPower();
  void    setPower(int power);
  void    stop();
  void    brake();
  void    hold();
  bool    isStalled();
  int32_t setDutyLimit(int duty_limit);
  void    restoreDutyLimit(int old_value);
};
```

---

## 7.3 カラーセンサー（`spike/pup/colorsensor.h`）

```c
typedef struct { /* r, g, b */ } pup_color_rgb_t;
typedef pbio_color_hsv_t pup_color_hsv_t;   /* h, s, v */

pup_device_t     *pup_color_sensor_get_device(pbio_port_id_t port);

pup_color_rgb_t   pup_color_sensor_rgb(pup_device_t *pdev);
pup_color_hsv_t   pup_color_sensor_color(pup_device_t *pdev, bool surface);  /* 離散化された色 */
pup_color_hsv_t   pup_color_sensor_hsv(pup_device_t *pdev, bool surface);    /* 生のHSV */
int32_t           pup_color_sensor_reflection(pup_device_t *pdev);           /* 反射光 0-100 */
int32_t           pup_color_sensor_ambient(pup_device_t *pdev);              /* 環境光 0-100 */

pbio_error_t      pup_color_sensor_light_set(pup_device_t *pdev, int32_t bv1, int32_t bv2, int32_t bv3);
pbio_error_t      pup_color_sensor_light_on(pup_device_t *pdev);
pbio_error_t      pup_color_sensor_light_off(pup_device_t *pdev);

pup_color_hsv_t  *pup_color_sensor_detectable_colors(int32_t size, pup_color_hsv_t *colors);
```

- `surface` 引数: `true` = 表面（センサー自身のLEDで照らして測る）、`false` = 光源（環境光）。
- `detectable_colors()` で「識別対象の色セット」を登録すると、`color()` がその中の最近傍を返す。
  → **ボトルの黄/青/赤、ドロップゾーンの色、ゲートのラベル色を絞り込むのに使える。**
- ライントレースは `reflection()`（反射光）が基本。

### C++ ラッパ（`libcpp/spike/ColorSensor.h`）

```cpp
class ColorSensor {
public:
  ColorSensor(EPort port);
  RGB      getRGB();
  HSV      getColor(bool surface = true);
  HSV      getHSV(bool surface = true);
  int32_t  getReflection();
  int32_t  getAmbient();
  void     setLight(int32_t bv1, int32_t bv2, int32_t bv3);
  void     lightOn();
  void     lightOff();
  void     setDetectableColors(int32_t size, HSV *colors);
};
```

---

## 7.4 フォースセンサー（`spike/pup/forcesensor.h`）

```c
pup_device_t *pup_force_sensor_get_device(pbio_port_id_t port);
float         pup_force_sensor_force(pup_device_t *pdev);           /* [N] */
float         pup_force_sensor_distance(pup_device_t *pdev);        /* ボタンの押し込み量 */
bool          pup_force_sensor_pressed(pup_device_t *pdev, float force);  /* 閾値付き */
bool          pup_force_sensor_touched(pup_device_t *pdev);
```

> **競技規約 5.8: スタート操作に許されるのはフォースセンサーのみ。**
> キャリブレーションの各ステップの確定にも使うのが定番（本リポジトリの実装もそうしている）。

---

## 7.5 距離センサー（`spike/pup/ultrasonicsensor.h`）

```c
pup_device_t *pup_ultrasonic_sensor_get_device(pbio_port_id_t port);
int32_t       pup_ultrasonic_sensor_distance(pup_device_t *pdev);   /* [mm]、検出なしは負値。内部は DISTL */
bool          pup_ultrasonic_sensor_presence(pup_device_t *pdev);   /* 他の超音波源の存在検知 */
pbio_error_t  pup_ultrasonic_sensor_light_set(pup_device_t *pdev, ...);
pbio_error_t  pup_ultrasonic_sensor_light_on(pup_device_t *pdev);
pbio_error_t  pup_ultrasonic_sensor_light_off(pup_device_t *pdev);
```

SPIKE API の `getDistance()` / `pup_ultrasonic_sensor_distance()` は **DISTL**（加工済み mm）を返す。
弱いエコーは **-1**（無反射）になる。ボトルのような曲面ではこれが起きやすい。

生の往復エコー時間が要るときは pbio を直接叩く（`sumo-probe-detect` がこれ）：

> ⚠️ **ここから下は実体ヘッダ未確認。** このファイルの他の節と違い、`pup_device_get_values()` と
> `PBIO_IODEV_MODE_*` は `sumo-probe-detect` の実装から起こしたもので、ヘッダから抽出していない。
> **戻り値の型・引数・宣言ヘッダ・7.1 に足すべき `#include` を、ローカルで確認して直すこと**：
>
> ```
> grep -rn "pup_device_get_values\|PUP_ULTRASONIC_SENSOR__" ~/etrobo/spike-rt/drivers/include/
> ```

```c
pup_device_t *pdev = pup_ultrasonic_sensor_get_device(PBIO_PORT_ID_F);
int32_t traw_us = 0;
pbio_error_t err = pup_device_get_values(
    pdev, PBIO_IODEV_MODE_PUP_ULTRASONIC_SENSOR__TRAW, &traw_us);
/* 距離[mm] = TRAW[µs] × 343 / 2000（音速 343 m/s、往復） */
```

| # | モード | 型 | 単位 | 内容 |
|---|---|---|---|---|
| 0 | DISTL | int16 | mm | SPIKE API が使う長距離測距。弱いエコーは -1 |
| 1 | DISTS | int16 | mm | 短距離高速 |
| 4 | **TRAW** | int32 | **µs** | **生の往復エコー時間**（14577µs ≒ 2500mm） |
| 7 | ADRAW | int16 | – | 受信振幅の生値 ⚠️**未確認**（名前からの推測。使う前にヘッダで確認する） |

**この表は使うモードだけ抜いたもの。** 2 / 3 / 5 / 6 / 8 は調べていないだけで、欠番ではない。

モード切替のあと **50ms は stale データ**が返る。計測中に DISTL と TRAW を往復しないこと。
`-1` はドライバエラーではなく DISTL の「エコーなし」。
エラーと分けたいなら、`pup_device_get_values()` がステータスを返すかどうかを上の ⚠️ と合わせて確認すること。

---

## 7.6 IMU（`spike/hub/imu.h`）

```c
pbio_error_t hub_imu_init(void);
bool         hub_imu_is_ready(void);
bool         hub_imu_is_stationary(void);
void         hub_imu_set_tilt(float angle);                  /* ハブの取り付け傾きを補正 */
void         hub_imu_get_acceleration(float accel[3]);       /* [mm/s^2] */
void         hub_imu_get_angular_velocity(float angv[3]);    /* [deg/s] */
float        hub_imu_get_temperature(void);
float        hub_imu_get_heading(void);                      /* [deg] */
void         hub_imu_reset_heading(void);
```

> **Re-HackS ではラージハブが地面に対して斜めに取り付けられている**（→ 04_robot_rehacks.md）。
> `hub_imu_set_tilt()` で傾きを与えて車体座標で読めるようにする。
> `hub_imu_init()` の後 `hub_imu_is_ready()` が true になるまで待つこと。

---

## 7.7 ハブの入出力

### ボタン（`spike/hub/button.h`）
```c
typedef enum _hub_button_t {
    /* HUB_BUTTON_LEFT / CENTER / RIGHT / BLUETOOTH */
} hub_button_t;

pbio_error_t hub_button_is_pressed(hub_button_t *pressed);   /* ビットマスクで返る */
```

### ディスプレイ 5×5 LED（`spike/hub/display.h`）
```c
pbio_error_t hub_display_orientation(uint8_t up);
pbio_error_t hub_display_off(void);
pbio_error_t hub_display_pixel(uint8_t row, uint8_t column, uint8_t brightness);
pbio_error_t hub_display_image(uint8_t *image);
pbio_error_t hub_display_number(const int8_t num);           /* -99〜99 */
pbio_error_t hub_display_char(const char c);
pbio_error_t hub_display_text(const char *text, uint32_t on, uint32_t off);
pbio_error_t hub_display_text_scroll(const char *text, uint32_t delay);
```
> 競技本番でPCが使えない場面のフィードバック手段として重要。
> キャリブレーションの段階表示（`B` → `W` → `S` → `G` 等）に使うのが定番。

### スピーカー（`spike/hub/speaker.h`）
```c
void hub_speaker_set_volume(uint8_t volume);
void hub_speaker_play_tone(uint16_t frequency, int32_t duration);
void hub_speaker_stop(void);
```

### ステータスライト（`spike/hub/light.h`）
```c
pbio_error_t hub_light_on_hsv(const pbio_color_hsv_t *hsv);
pbio_error_t hub_light_on_color(pbio_color_t color);
pbio_error_t hub_light_off(void);
```

### バッテリー（`spike/hub/battery.h`）
```c
uint16_t hub_battery_get_voltage(void);   /* [mV] */
uint16_t hub_battery_get_current(void);   /* [mA] */
```
> **モータ出力は電圧に依存する。** 走行の再現性を上げたいならバッテリー電圧で
> 出力を補正するのが定石（`study-battery` はこれを調べるためのもの）。

### Bluetooth（`spike/hub/bluetooth.h`）
```c
pbio_error_t hub_bluetooth_enable_advertising(void);
pbio_error_t hub_bluetooth_disable_advertising(void);
pbio_error_t hub_bluetooth_is_connected(bool *connected);
```

### システム（`spike/hub/system.h`）
```c
void hub_system_shutdown(void);
```

---

## 7.8 C++ クラス一覧（`libcpp/spike/`）

```
Battery.h   Button.h   Clock.h   ColorSensor.h   Display.h   ForceSensor.h
IMU.h       Light.h    Motor.h   Port.h          Speaker.h   UltrasonicSensor.h
```

C++で書く場合は `Makefile.inc` に `SRCLANG = c++` を指定する。

---

## 7.9 注意点

- `spike-rt/sdk/common/compat/` の `spikeapi.h` / `ev3api.h` / `ev3.h` / `app_common.cfg` /
  `api.cfg.h` / `spikeapi.cfg` は**すべて 0バイトの空ファイル**。
  互換ヘッダ経由で書くつもりなら、実体があるか確認すること。
- シミュレータ側（Athrill/ASP3）では SPIKE API の全てが実装されていない
  （参加規約に「例：ディスプレイ」と明記）。**実機とシミュレータでAPI差分がある。**
  技術教育1 の 3.3「シミュレーター走行体と実機走行体のAPIの違い」を参照。
- ベーシックは SPIKE標準の MicroPython で書いてもよいが、実行委員会のサポート対象外。
