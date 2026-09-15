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

    // 実測した黒ラインの判定窓。valid のときは青の窓より先に見る。
    //
    // カラーセンサの彩度は chroma/max、つまり「一番強いチャンネルに対する差の比」
    // なので、黒のように全チャンネルが小さいところでは、わずかな差でも
    // 彩度が50前後まで跳ね上がる。しかも LEGO のセンサは黒の上で青寄りの
    // 色相を返しやすい。結果として黒は「色相が青・彩度もそこそこ・明度だけ低い」
    // という値になり、明度の下限をゆるめた瞬間に青の窓へ滑り込んでしまう。
    // 黒も実測して先に弾くことで、「青の窓を広げる」ことと
    // 「黒を青と言わない」ことを両立させる。
    //
    // clampBlueWindowAboveBlack() が入れる窓は、色相と彩度を 0〜全域に
    // 開けたまま明度の上限だけを絞ったものになる（黒の上で信用できるのは
    // 明度だけなので）。手で別の窓を入れることもできる。
    CalibratedColor black {};
};

// 実測した1色ぶんの代表点。最近傍判定の基準に使う。
struct ColorReference {
    bool valid {false};
    int32_t hue {0};
    int32_t saturation {0};
    int32_t value {0};
};

// 最近傍判定に使う代表点の集まり。
// 絶対的なしきい値を持たず「どれに一番近いか」だけで色を決めるので、
// 会場照明で全体が明るく／暗くなっても境界が一緒に動く。
struct ColorReferences {
    ColorReference blue {};
    ColorReference black {};
    ColorReference white {};

    // 青マーカーのエッジ側（黒や白と混ざって暗く・薄く見えるところ）の代表点。
    // ライントレースは線の端を追うので、マーカーの真ん中だけを代表点にすると
    // 通過中のほとんどが「青より黒に近い」になってしまう。
    // エッジの代表点を足しておくと、そこも青の側へ寄せられる。
    // 一致したら Blue を返す点で blue と同じ扱い。
    ColorReference blueEdge {};

    // 2位の候補とこの割合(%)以上コストが離れていないと、
    // どの色とも決めずに Unknown を返す。
    // 100 なら「勝ってさえいればよい」、150 なら「1.5倍以上引き離すこと」。
    // 青と黒が競っている微妙なサンプル（マーカーの境目など）を
    // 青と言い切らないための余裕。
    int32_t requiredCostRatioPercent {150};
};

// H/S/V と代表点との距離（コスト）。小さいほど近い。
//
// SPIKE-RT（pbio）の cb_get_hsv_cost と同じ形で、色相・彩度・明度の差に
// 重みを付けた二乗和を取る。pbio 版には「候補の彩度が低いほど不利にする」
// 補正が入っているが、あれは候補が彩度100の理想色で固定されている前提の
// 調整なので、実測した代表点どうしを比べるここでは外してある。
int32_t hsvMatchCost(int32_t hue, int32_t saturation, int32_t value,
                     const ColorReference& reference);

// 代表点のうち、もっとも近いものの色を返す。
// どれとも十分に近くない（2位と差が付かない）場合は Unknown。
CourseColor classifyByNearestReference(int32_t hue, int32_t saturation, int32_t value,
                                       const ColorReferences& references);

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

// 実測した黒と重ならないように、青の窓の下限を引き上げる。
//
// calibrateBlue() は実測範囲に固定の margin を足して窓を作るが、
// 明度の margin は 20 もあるので、実測した青の明度下限が 25 なら
// 窓の下限は 5 まで落ちる。黒の明度はだいたい 5〜15 なので、
// これだけで黒が丸ごと青の窓に入ってしまう。
// 黒の実測上限と青の実測下限のあいだへ境界を置き直して、
// 「青の窓を広げすぎて黒に届く」ことを構造的に防ぐ。
//
// guardPercent は境界をどちら寄りに置くか。0 なら黒の上限ぎりぎり（青を
// 取りこぼしにくいが誤検知しやすい）、100 なら青の下限ぎりぎり（誤検知
// しにくいが青を取りこぼしやすい）。既定の 50 は両者の中間。
//
// あわせて thresholds.black に黒の窓を入れるので、classifyHsv() は
// 青より先に黒を弾くようになる。
//
// 黒と青の実測範囲が重なっていて境界を引けない場合は、青の実測下限を
// そのまま境界にする（青を取りこぼしてでも黒を青と言わない側に倒す）。
// 呼び出し側は measured の重なりを見て警告すること。
ColorThresholds clampBlueWindowAboveBlack(const ColorThresholds& base,
                                          const CalibratedColor& measuredBlue,
                                          const CalibratedColor& measuredBlack,
                                          int32_t guardPercent = 50);

// HSV値からコース上の色を判別する。
// 判別できない場合は CourseColor::Unknown を返す。
CourseColor classifyHsv(int32_t hue, int32_t saturation, int32_t value,
                        const ColorThresholds& thresholds = ColorThresholds{});

// ログ出力用の色名（日本語）
const char* toColorName(CourseColor color);

}  // namespace kait
