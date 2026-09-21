// シミュレータの入口。app.cpp の main_task / solution_task をそのまま呼び、
// 8msごとに世界を進めて、走行体の軌跡とログを JSON で標準出力へ書く。
//
//   whale-sim --map course.ppm --start X,Y,向き [--course L|R]
//             [--bottle 名前,X,Y,半径,色]... [--max-sec 180]
//   whale-sim --print-gates   # ETラリーのゲート配置（L/R両方、ローカル座標）だけをJSONで出す
//
// ふつうは tools/sim/sim.py（make params の画面や make sim）から呼ばれる。
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <new>
#include <string>
#include <vector>

#include "Calibration.hpp"
#include "Plan.hpp"
#include "Plans/Plans.hpp"
#include "Robot.hpp"
#include "World.hpp"
#include "app.h"

extern kait::Plan plan;  // app.cpp が組み立てる台本

// ---------------------------------------------------------------- TOPPERS の代わり --

extern "C" {
ER dly_tsk(RELTIM) { return E_OK; }
ER sta_cyc(ID) { return E_OK; }
ER ext_tsk(void) { return E_OK; }
}

// ------------------------------------------------------- ヒープの使用量を数える --
// 実機のヒープは32KBしかなく（SPIKE-RT の drivers/newlib_stub.c）、台本の組み立てが
// そこに収まらないとキャリブレーションの直後に落ちる（doc/design/memory.md）。
// PCで組み立てたときの使用量をJSONに出し、tools/sim/test_sim.py が上限を見張る。
namespace {
long gHeapBytes = 0;   // 確保を頼んだ合計 [バイト]
long gHeapCount = 0;   // 確保した回数（実機ではこの数だけ管理領域も要る）
bool gHeapCounting = false;
}  // namespace

void* operator new(std::size_t bytes) {
  if (gHeapCounting) {
    gHeapBytes += static_cast<long>(bytes);
    ++gHeapCount;
  }
  void* p = std::malloc(bytes != 0 ? bytes : 1);
  if (p == nullptr) {
    throw std::bad_alloc();
  }
  return p;
}

void operator delete(void* p) noexcept { std::free(p); }
void operator delete(void* p, std::size_t) noexcept { std::free(p); }

namespace {

bool gLeftCourse = true;
FILE* gLog = nullptr;  // Bluetooth の代わりのログ先（main で作る）

bool parseColor(const std::string& name, uint8_t rgb[3]) {
  struct { const char* name; uint8_t rgb[3]; } colors[] = {
      {"red", {232, 56, 40}}, {"blue", {3, 110, 184}}, {"yellow", {255, 234, 0}},
      {"green", {0, 153, 68}}, {"black", {40, 40, 40}}, {"white", {245, 245, 245}},
  };
  for (auto& c : colors) {
    if (name == c.name) {
      std::memcpy(rgb, c.rgb, 3);
      return true;
    }
  }
  return false;
}

std::vector<std::string> split(const std::string& s, char sep) {
  std::vector<std::string> out;
  size_t start = 0;
  for (size_t i = 0; i <= s.size(); ++i) {
    if (i == s.size() || s[i] == sep) {
      out.push_back(s.substr(start, i - start));
      start = i + 1;
    }
  }
  return out;
}

void writeJsonString(FILE* out, const std::string& s) {
  std::fputc('"', out);
  for (unsigned char c : s) {
    if (c == '"' || c == '\\') std::fprintf(out, "\\%c", c);
    else if (c == '\n') std::fputs("\\n", out);
    else if (c < 0x20) std::fprintf(out, "\\u%04x", c);
    else std::fputc(c, out);
  }
  std::fputc('"', out);
}

[[noreturn]] void usage(const char* why) {
  std::fprintf(stderr, "whale-sim: %s\n", why);
  std::exit(2);
}

void writeGateArray(FILE* out, bool leftCourse) {
  std::fputc('[', out);
  const std::vector<kait::RallyGateView> views = kait::rallyGateViews(leftCourse);
  for (size_t i = 0; i < views.size(); ++i) {
    const kait::RallyGateView& v = views[i];
    std::fprintf(out, "%s{\"order\":%d,\"color\":", i ? "," : "", v.order);
    writeJsonString(out, v.colorName);
    std::fprintf(out, ",\"leg1\":[%.1f,%.1f],\"leg2\":[%.1f,%.1f]}", v.leg1X, v.leg1Y, v.leg2X, v.leg2Y);
  }
  std::fputc(']', out);
}

// ETラリーのゲート配置（L/R両方、ローカル座標）だけをJSONで出す（走らせない。
// GUIがコースを開いた時点で使う。地図の実座標へは tools/sim/sim.py が既知の格子
// キャリブレーションを足して直す）。
void printGates() {
  std::fputs("{\"L\":", stdout);
  writeGateArray(stdout, true);
  std::fputs(",\"R\":", stdout);
  writeGateArray(stdout, false);
  std::fputs("}\n", stdout);
}

}  // namespace

// ---------------------------------------------------------------- キャリブレーションの代わり --

namespace kait {
// 実機はボタンで黒・白を測る（src/Calibration.cpp）。シミュレータは画像の黒と白で決める。
// 青の判定窓は測らない（無効のまま。src/Color.hpp の色相帯だけで判定する）。
void calibrate() {
  const uint8_t black[3] = {4, 0, 0}, white[3] = {255, 255, 255};
  robot().log = gLog;
  robot().leftCourse = gLeftCourse;
  robot().blackBrightness = sim::World::measureReflection(black);
  robot().whiteBrightness = sim::World::measureReflection(white);
  robot().targetBrightness = (robot().blackBrightness + robot().whiteBrightness) / 2;
  robot().print("キャリブレーション（シミュレータ）: 黒 %d / 白 %d / 目標 %d / %sコース\n",
                robot().blackBrightness, robot().whiteBrightness, robot().targetBrightness,
                gLeftCourse ? "L" : "R");
}
}  // namespace kait

int main(int argc, char** argv) {
  std::string mapPath, start;
  double maxSec = 180.0;
  std::vector<std::string> bottleArgs;
  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    auto next = [&]() -> std::string {
      if (i + 1 >= argc) usage(("値がありません: " + a).c_str());
      return argv[++i];
    };
    if (a == "--print-gates") { printGates(); return 0; }
    else if (a == "--map") mapPath = next();
    else if (a == "--course") gLeftCourse = next() != "R";
    else if (a == "--start") start = next();
    else if (a == "--bottle") bottleArgs.push_back(next());
    else if (a == "--max-sec") maxSec = std::atof(next().c_str());
    else usage(("知らない引数: " + a).c_str());
  }

  sim::World& w = sim::world();
  if (mapPath.empty() || !w.loadMap(mapPath)) usage("コース画像（--map のPPM）を読めません");

  // 開始位置（カラーセンサを置く点と向き）。名前つきの位置は tools/sim/sim.py にある
  const auto sv = split(start, ',');
  if (sv.size() != 3) usage("--start は X,Y,向き（カラーセンサの位置）");
  const sim::Pose startPose = {std::atof(sv[0].c_str()), std::atof(sv[1].c_str()), std::atof(sv[2].c_str())};
  w.placeBySensor(startPose);

  for (const std::string& arg : bottleArgs) {
    const auto v = split(arg, ',');
    sim::Bottle b {};
    if (v.size() != 5 || !parseColor(v[4], b.rgb)) usage("--bottle は 名前,X,Y,半径,色");
    b.name = v[0];
    b.x = std::atof(v[1].c_str());
    b.y = std::atof(v[2].c_str());
    b.r = std::atof(v[3].c_str());
    w.bottles.push_back(b);
  }

  // ログは Bluetooth の代わりにメモリへ書かせ、1周期ごとに時刻をつけて拾う
  char* logBuf = nullptr;
  size_t logLen = 0, logRead = 0;
  gLog = open_memstream(&logBuf, &logLen);
  std::vector<std::pair<double, std::string>> logLines;
  std::string partial;
  auto collectLog = [&](double t) {
    std::fflush(gLog);
    for (; logRead < logLen; ++logRead) {
      const char c = logBuf[logRead];
      if (c == '\n') {
        logLines.emplace_back(t, partial);
        partial.clear();
      } else {
        partial += c;
      }
    }
  };

  // 走行体を作り、calibrate()（上の代わり）を呼び、台本を組み立てる。ここは app.cpp のまま
  gHeapCounting = true;
  main_task(0);
  gHeapCounting = false;
  collectLog(0);

  const double dt = 0.008;
  std::vector<std::vector<double>> frames;
  auto record = [&](double t) {
    const sim::Pose p = w.pose();
    int h, s, v;
    w.hsv(h, s, v);
    std::vector<double> f = {t, p.x, p.y, p.deg, w.armDeg(), static_cast<double>(w.reflection()),
                             static_cast<double>(h), static_cast<double>(s), static_cast<double>(v),
                             w.sonarMm()};
    for (const sim::Bottle& b : w.bottles) {
      f.push_back(b.x);
      f.push_back(b.y);
    }
    frames.push_back(std::move(f));
  };

  std::string end = "時間切れ（" + std::to_string(static_cast<int>(maxSec)) + "秒）";
  record(0);
  long tick = 0;
  while (true) {
    const double t = w.nowUs() / 1e6;
    if (plan.finished()) {
      end = "台本を最後まで走った";
      break;
    }
    if (t >= maxSec) break;
    if (w.offMap()) {
      end = "コースの外に出た";
      break;
    }
    solution_task(0);
    collectLog(t);
    w.step(dt);
    if (++tick % 2 == 0) record(w.nowUs() / 1e6);
  }
  record(w.nowUs() / 1e6);
  collectLog(w.nowUs() / 1e6);
  if (!partial.empty()) logLines.emplace_back(w.nowUs() / 1e6, partial);

  // ---- JSON ----
  FILE* out = stdout;
  const sim::RobotShape shape = sim::World::shape();
  std::fprintf(out, "{\"meta\":{\"course\":\"%s\",\"mmPerPx\":%g,\"mapWidthPx\":%d,\"mapHeightPx\":%d,",
               gLeftCourse ? "L" : "R", sim::World::kMmPerPx, w.mapWidthPx, w.mapHeightPx);
  std::fprintf(out,
               "\"shape\":{\"tread\":%g,\"front\":%g,\"rear\":%g,\"width\":%g,\"colorSensor\":%g,\"sonar\":%g},",
               shape.treadMm, shape.frontMm, shape.rearMm, shape.widthMm, shape.colorSensorMm, shape.sonarMm);
  std::fprintf(out, "\"planHeapBytes\":%ld,\"planHeapCount\":%ld,", gHeapBytes, gHeapCount);
  std::fprintf(out, "\"startHeadingDeg\":%.2f,\"target\":%d,\"frameFields\":[\"t\",\"x\",\"y\",\"deg\",\"arm\","
               "\"reflection\",\"h\",\"s\",\"v\",\"sonar\"],\"end\":",
               startPose.deg, kait::robot().targetBrightness);
  writeJsonString(out, end);
  std::fputs(",\"bottles\":[", out);
  for (size_t i = 0; i < w.bottles.size(); ++i) {
    const sim::Bottle& b = w.bottles[i];
    std::fprintf(out, "%s{\"name\":", i ? "," : "");
    writeJsonString(out, b.name);
    std::fprintf(out, ",\"r\":%g,\"rgb\":[%d,%d,%d]}", b.r, b.rgb[0], b.rgb[1], b.rgb[2]);
  }
  std::fputs("]},\"frames\":[", out);
  for (size_t i = 0; i < frames.size(); ++i) {
    std::fputs(i ? ",[" : "[", out);
    for (size_t j = 0; j < frames[i].size(); ++j) {
      std::fprintf(out, j ? ",%.1f" : "%.3f", frames[i][j]);
    }
    std::fputc(']', out);
  }
  std::fputs("],\"log\":[", out);
  for (size_t i = 0; i < logLines.size(); ++i) {
    std::fprintf(out, "%s[%.3f,", i ? "," : "", logLines[i].first);
    writeJsonString(out, logLines[i].second);
    std::fputc(']', out);
  }
  std::fputs("]}\n", out);
  return 0;
}
