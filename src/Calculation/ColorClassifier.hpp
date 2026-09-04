#pragma once
#include <cstdint>

namespace kait {

// コース上で識別したい色。
// カラーセンサのHSV値から ColorClassifier が判別する。
enum class CourseColor {
    Unknown,
    Black,
    White,
    Red,
    Yellow,
    Green,
    Blue,
};

// 実測した色の判定窓。色相だけでなく彩度・明度も範囲で見る。
// 色相だけだと、影や光沢のように「青っぽいが青マーカーではないもの」を
// 拾ってしまう。実測時に見えた H/S/V の振れ幅から窓を作ることで、
// そのマーカーらしさで弾けるようにする。
//
// 色相が0度をまたぐ色（赤）には使わない前提。青は210前後なので問題ない。
struct CalibratedColor {
    bool valid {false};
    int32_t hueMin {0},        hueMax {0};
    int32_t saturationMin {0}, saturationMax {0};
    int32_t valueMin {0},      valueMax {0};
};

// 実測値から窓を広げる余裕。走行中はセンサの高さや環境光で値が動くので、
// 測ったときの範囲そのままだと狭すぎる。
struct ColorWindowMargin {
    int32_t hue {12};         // 色相はもっとも安定するので狭め
    int32_t saturation {15};
    int32_t value {20};       // 明度は距離と環境光で一番動くので広め
};

// H/S/V が窓の中に入っているか
bool withinColorWindow(int32_t hue, int32_t saturation, int32_t value,
                       const CalibratedColor& window);

// 色判別のしきい値。試走会でコースの照明に合わせて調整する前提で、
// すべて外から差し替えられるようにしている。
// 色相(h)は [0,359]、彩度(s)・明度(v)は [0,100] を想定する。
struct ColorThresholds {
    // 無彩色の判定。彩度がこれ未満なら明度だけで白黒を決める
    int32_t achromaticSaturation {25};
    // 明度がこれ以下なら黒とみなす
    int32_t blackValue {20};
    // 明度がこれ以上なら白とみなす
    int32_t whiteValue {55};

    // 有彩色の色相境界（下限を含み、上限を含まない）
    int32_t redHueMax {20};      // [0, 20)   と [redHueMin, 360) が赤
    int32_t yellowHueMax {75};   // [20, 75)  が黄
    int32_t greenHueMax {165};   // [75, 165) が緑
    int32_t blueHueMax {265};    // [165,265) が青
    int32_t redHueMin {330};     // [330,360) も赤

    // 実測した青の判定窓。valid のときは色相帯ではなくこの窓で青を決める。
    // 窓から外れたものは、色相が青の帯に入っていても青とはみなさない。
    CalibratedColor blue {};
};

// 実測した青マーカーの H/S/V の範囲から判定窓を作って組み込む。
//
// 色相の帯はコース印刷と会場照明で動くので、既定値のままだと
// 会場によっては青を拾えない。シナリオの区切りが青の検知なので、
// ここがずれると何も切り替わらなくなる。
//
// 測定中に見えた最小・最大に margin を足したものを窓にする。
// あわせて色相帯も窓に合わせて寄せておく（窓が無効なときの保険）。
ColorThresholds calibrateBlue(const ColorThresholds& base,
                              int32_t hueMin, int32_t hueMax,
                              int32_t saturationMin, int32_t saturationMax,
                              int32_t valueMin, int32_t valueMax,
                              const ColorWindowMargin& margin = ColorWindowMargin{});

// HSV値からコース上の色を判別する。
// 判別できない場合は CourseColor::Unknown を返す。
CourseColor classifyHsv(int32_t hue, int32_t saturation, int32_t value,
                        const ColorThresholds& thresholds = ColorThresholds{});

// ログ出力用の色名（日本語）
const char* toColorName(CourseColor color);

}  // namespace kait
