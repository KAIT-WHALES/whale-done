#pragma once
#include <libcpp/spike/ColorSensor.h>
#include <cstdint>

namespace kait {

class ColorSensor {
public:
    using RGB = spikeapi::ColorSensor::RGB;
    using HSV = spikeapi::ColorSensor::HSV;

    // setDetectableColors() に渡せる色数の上限（SPIKE-RT 側の CB_COLOR_MAP_SIZE）
    static constexpr int32_t kMaxDetectableColors = 30;

    ColorSensor();

    // センサの生のRGB値（各色10ビット、0〜1023）。
    // HSVの彩度は chroma/max の比なので、黒のように全チャンネルが小さいと
    // わずかな差でも大きな値になる。生のRGBを見れば「そもそも光が
    // 返ってきていない（＝黒）」のか「本当に色が付いている」のかを分けられる。
    void getRGB(RGB& rgb);

    // setDetectableColors() で登録した候補色のうち、もっとも近いものを返す。
    // 返るのは登録した候補色そのものなので、どれに一致したかは
    // 登録した値と突き合わせて判断する。
    // 候補を「実測した青」「実測した黒」だけにしておけば、
    // 絶対的なしきい値ではなく「青と黒のどちらに近いか」で判定できる。
    void getColor(HSV& hsv);

    // 近似なしの生のHSV
    void getHSV(HSV& hsv);

    // センサの光をどれだけ反射したか（％）。中身は (r+g+b)*100/3072 なので、
    // HSVのVと違って比を取らない素の明るさ。黒と青の差がそのまま出る。
    int32_t getReflection();

    // 周囲の光の強さ（％）
    int32_t getAmbient();

    // getColor() が返す候補色を差し替える。
    // SPIKE-RT 側が内部の配列へコピーするので、呼び出し側は
    // 渡した配列を保持し続けなくてよい。
    void setDetectableColors(const HSV* colors, int32_t size);

private:
    spikeapi::ColorSensor colorSensor_;
};

}
