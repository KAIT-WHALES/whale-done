#pragma once

namespace kait {

// 台本で使う色。カラーセンサのHSV値をしきい値で分類した結果。
enum class Color { None, Black, White, Red, Yellow, Green, Blue };

// ══ 実機で合わせる値 ═══════════════════════════════════════════════
// カラーセンサのHSVは h:0-359度（色相）, s:0-100%（鮮やかさ）, v:0-100%（明るさ）。
//
// 判定の順番は「暗いか」→「色みが無いか」→「どの色相か」。
// 色みの薄いところ（灰色）は無理に色を決めず None にする。
constexpr int kBlackMaxV = 12;   // これより暗ければ黒
constexpr int kWhiteMaxS = 15;   // 色みがこれ以下で
constexpr int kWhiteMinV = 60;   // これより明るければ白
constexpr int kChromaMinS = 30;  // 色みがこれ未満なら灰色とみなし、色を決めない

// 色相の範囲。赤は0度をまたぐので下限と上限が逆に見える。
constexpr int kRedMinH = 340;    // 340度〜360度、または
constexpr int kRedMaxH = 20;     // 0度〜20度が赤
constexpr int kYellowMinH = 40;
constexpr int kYellowMaxH = 75;
constexpr int kGreenMinH = 90;
constexpr int kGreenMaxH = 175;
constexpr int kBlueMinH = 190;
constexpr int kBlueMaxH = 260;
// ═════════════════════════════════════════════════════════════════

// 青の判定窓（h/s/vそれぞれの範囲）。src/Calibration.cpp が起動時に青ライン直上を
// 測り、境目の見え方（同ファイルの kBlueEdge*）と合わせて埋める。埋まるまでは
// 無効（valid=false）で、キャリブで「固定値」を選んだときも無効に戻し、
// そのときは下の色相帯（kBlueMinH〜kBlueMaxH）だけで判定する。
//
// 青ライン直上でじっと止めたときの見え方と、ライントレース中に境目を横切るときの
// 見え方はけっこう違う。直上だけで判定基準を作ると、境目の色を誤検知（または
// 未検知）しやすいため、境目のぶんまで含めた範囲を窓にする。
struct BlueWindow {
  bool valid {false};
  int hueMin {0}, hueMax {0};
  int satMin {0}, satMax {0};
  int valMin {0}, valMax {0};
};

// HSV値から色を決める。センサに触らないので make test で確かめられる。
inline Color classifyColor(int h, int s, int v, const BlueWindow& blueWindow = BlueWindow{}) {
  // 実測した窓があるなら、白黒の判定より先に見る（彩度が低い青が無彩色へ
  // 落ちるのを避けるため）。
  if (blueWindow.valid && h >= blueWindow.hueMin && h <= blueWindow.hueMax &&
      s >= blueWindow.satMin && s <= blueWindow.satMax && v >= blueWindow.valMin &&
      v <= blueWindow.valMax) {
    return Color::Blue;
  }
  if (v <= kBlackMaxV) {
    return Color::Black;
  }
  if (s <= kWhiteMaxS && v >= kWhiteMinV) {
    return Color::White;
  }
  if (s < kChromaMinS) {
    return Color::None;  // 色みが薄い。白でも黒でもない灰色
  }
  if (h >= kRedMinH || h <= kRedMaxH) {
    return Color::Red;
  }
  if (h >= kYellowMinH && h <= kYellowMaxH) {
    return Color::Yellow;
  }
  if (h >= kGreenMinH && h <= kGreenMaxH) {
    return Color::Green;
  }
  if (h >= kBlueMinH && h <= kBlueMaxH) {
    // 窓があるのにそこへ入らなかったものは、色相が青の帯でも青としない
    // （影や光沢のような「青っぽいだけのもの」を弾くのが窓の役目）。
    return blueWindow.valid ? Color::None : Color::Blue;
  }
  return Color::None;  // どの範囲にも入らない色相（水色や紫など）
}

// ログに出す終了理由
inline const char* colorReason(Color color) {
  switch (color) {
    case Color::Black:  return "黒を検知";
    case Color::White:  return "白を検知";
    case Color::Red:    return "赤を検知";
    case Color::Yellow: return "黄を検知";
    case Color::Green:  return "緑を検知";
    case Color::Blue:   return "青を検知";
    case Color::None:   break;
  }
  return "色を検知";
}

}  // namespace kait
