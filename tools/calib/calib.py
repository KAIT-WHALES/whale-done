#!/usr/bin/env python3
"""誤差のキャリブレーション。

実機で測った「指示した値」と「メジャーで測った実際の値」から、ずれを補う倍率を計算して
params/*.yml の「実機で合わせる値」へ書き戻す。

    make calib                # これで起動する（python3 が無ければ Docker の中で起動する）
    python3 tools/calib/calib.py [--port 8767] [--no-browser]
    python3 tools/calib/calib.py --report          # 画面を出さず、いまの測定値から計算だけする

手順は doc/calibration.md。おおまかには次の4つ。

    1. app.cpp の makeCalibPlan を有効にして make build → make upload
    2. 走らせる（src/Plans/Calib.cpp）。Bluetoothシリアルに CALIB で始まる行が出る
    3. その行をこの画面に貼り、メジャーで測った実際の値を入れる
    4. 「params/*.yml に書き戻す」で補正値を保存し、make build → make upload

計算するのは4つ。

    kDistanceScale       (params/Robot.yml) … 走った距離の倍率。車輪の滑りぶん
    kHeadingScale        (params/Robot.yml) … 回った角度の倍率
    kSonarBiasMm         (params/Moves.yml) … untilClose が見る距離センサの読みのずれ

まっすぐさ（走っている間に曲がるぶん）は補正値を書かない。straight() が
.straightByBoth でジャイロを見ながら向きを保つので、左右差は走りながら直っている。
測った曲がりは「保ててるか」の確認として画面に出すだけ。

実機で読む値（回った角度・止まった位置）を測るための A4 の型紙は tools/calib/sheet.html。
この画面の「型紙を印刷」から開ける（http://localhost:8767/sheet）。等倍で印刷して使う。

測定値は tools/calib/measurements.json に残る（会場ごとに測り直すので、前回との比較に使う）。
使うのは Python の標準ライブラリと PyYAML だけ。書き戻しは tools/params/params.py の仕組みを借りる。
"""

import argparse
import json
import math
import re
import secrets
import sys
import webbrowser
from datetime import datetime, timezone
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT / "tools" / "params"))
import gen  # noqa: E402
import params  # noqa: E402

STORE = HERE / "measurements.json"

# 補正値の置き場所（yml のパスと値の名前）。どれも params/*.yml にある。
TARGETS = {
    "distanceScale": ("params/Robot.yml", "kDistanceScale"),
    "headingScale": ("params/Robot.yml", "kHeadingScale"),
    "sonarBiasMm": ("params/Moves.yml", "kSonarBiasMm"),
}

# 1m走るあいだにこれだけ曲がっていたら、向きを保ちきれていないとみなす [度/m]
STRAIGHT_VEER_LIMIT_DEG = 2.0

# これより読みがばらつく距離センサは、固定のずれを足しても直らない
# （doc/team/引き継ぎ_距離の信頼性判定.md）
SONAR_UNSTABLE_SD_MM = 20.0
# 読みが真の距離に比例していない（倍率がこれだけ1.0から外れる）なら、ずれを足すだけでは直らない
SONAR_GAIN_TOLERANCE = 0.05

CALIB_LINE = re.compile(r"CALIB\s+(?P<kind>\w+)\s+(?P<fields>.*)$")
FIELD = re.compile(r"(?P<key>\w+)=(?P<value>-?[\d.]+|\w+)")


class CalibError(ValueError):
    pass


# ---------------------------------------------------------------- ログの読み取り --


def parse_log(text):
    """走行体が出した CALIB の行を読み、測定の行に分ける。

    戻り値は {"straight": [...], "spin": [...], "sonar": [...]}。
    Bluetoothシリアルのログをそのまま貼ってよい（CALIB を含まない行は読み飛ばす）。
    """
    out = {"straight": [], "spin": [], "sonar": []}
    for line in text.splitlines():
        m = CALIB_LINE.search(line)
        if not m:
            continue
        fields = {f.group("key"): f.group("value") for f in FIELD.finditer(m.group("fields"))}
        kind = m.group("kind")
        try:
            if kind == "dist":
                out["straight"].append({
                    "trial": int(fields["trial"]),
                    "cmdMm": float(fields["cmdMm"]),
                    "shownMm": float(fields["shownMm"]),
                    "veerDeg": float(fields.get("veerDeg", 0.0)),
                    "scale": float(fields["scale"]) if "scale" in fields else None,
                    "actualMm": None,
                })
            elif kind == "spin":
                out["spin"].append({
                    "trial": int(fields["trial"]),
                    "cmdDeg": float(fields["cmdDeg"]),
                    "shownDeg": float(fields["shownDeg"]),
                    "scale": float(fields["scale"]) if "scale" in fields else None,
                    "actualDeg": None,
                })
            elif kind == "sonar":
                out["sonar"].append({
                    "trial": int(fields["trial"]),
                    "mode": fields.get("mode", "DISTL"),
                    "trueMm": float(fields["trueMm"]),
                    "n": int(fields.get("n", 0)),
                    "miss": int(fields.get("miss", 0)),
                    "mean": float(fields["mean"]),
                    "min": float(fields.get("min", fields["mean"])),
                    "max": float(fields.get("max", fields["mean"])),
                    "sd": float(fields.get("sd", 0.0)),
                })
        except (KeyError, ValueError) as e:
            raise CalibError(f"読めない行があります: {line.strip()}（{e}）") from None
    return out


def merge_rows(old, new, keep):
    """貼り直しても、手で入れた実測値（keep の欄）が消えないように引き継ぐ。

    同じ trial の行があればそこから、無ければ同じ位置の行から引き継ぐ。
    """
    by_trial = {}
    for i, row in enumerate(old):
        by_trial.setdefault(row.get("trial"), []).append((i, row))
    for i, row in enumerate(new):
        same = by_trial.get(row.get("trial"))
        source = same.pop(0)[1] if same else (old[i] if i < len(old) else None)
        if source is None:
            continue
        for key in keep:
            if row.get(key) is None and source.get(key) is not None:
                row[key] = source[key]
    return new


# ---------------------------------------------------------------- 計算 --


def mean(values):
    return sum(values) / len(values) if values else 0.0


def sd(values):
    """標準偏差（ばらつき）。値が1つなら0。"""
    if len(values) < 2:
        return 0.0
    m = mean(values)
    return math.sqrt(sum((v - m) ** 2 for v in values) / (len(values) - 1))


def fit_scale(pairs):
    """(走行体の表示, 実測) の並びから、表示に掛ける倍率を出す。

    倍率は原点を通る最小二乗（Σ表示×実測 ÷ Σ表示²）。長さの違う試行を混ぜても、
    長く走ったものが重く効く。ばらつきは試行ごとの比（実測÷表示）の標準偏差で見る。
    """
    pairs = [(s, a) for s, a in pairs if s is not None and a is not None and s != 0.0]
    if not pairs:
        return None
    denominator = sum(s * s for s, _ in pairs)
    if denominator == 0.0:
        return None
    ratio = sum(s * a for s, a in pairs) / denominator
    ratios = [a / s for s, a in pairs]
    return {
        "ratio": ratio,
        "n": len(pairs),
        "ratioSd": sd(ratios),
        "ratios": ratios,
        "worst": max(abs(a - ratio * s) for s, a in pairs),
    }


def scatter_warnings(fit, what):
    warnings = []
    if fit["n"] < 2:
        warnings.append(f"{what}の試行が1回しかありません。ばらつきが分からないので2回以上測ってください。")
    if fit["ratioSd"] > 0.03:
        warnings.append(
            f"{what}の試行ごとのばらつきが大きいです（σ={fit['ratioSd'] * 100:.1f}%）。"
            "倍率で直せるのは毎回同じぶんのずれだけなので、滑りやすい床・電池の残量・"
            "測り方のどれかを先に見直してください。"
        )
    return warnings


def raw_pairs(rows, shown_key, actual_key, current_scale):
    """（補正を外した表示, 実測）の並び。

    走行体が表示する値には、そのとき入っていた倍率がすでに掛かっている。ログに scale が
    あればそれで割って生の値に戻す（無ければ、いまの倍率で測ったものとみなす）。
    こうしないと、補正を入れたあとに同じログを計算し直したとき、倍率を二重に掛けてしまう。
    """
    pairs = []
    for row in rows:
        shown, actual = row.get(shown_key), row.get(actual_key)
        scale = row.get("scale")
        if scale in (None, 0):
            scale = current_scale or 1.0
        if shown is None or actual is None:
            continue
        pairs.append((shown / scale, actual))
    return pairs


def measured_ratios(rows, shown_key, actual_key):
    """実測 ÷ 表示（画面に出す説明用。補正を外す前の、そのとき見えていた比）。"""
    return [row[actual_key] / row[shown_key] for row in rows
            if row.get(shown_key) and row.get(actual_key)]


def scale_detail(rows, fit, shown_key, actual_key, current_scale):
    ratios = measured_ratios(rows, shown_key, actual_key)
    measured = mean(ratios) if ratios else 1.0
    scales = {row.get("scale") for row in rows if row.get(shown_key) and row.get(actual_key)}
    known = {s for s in scales if s is not None}
    if known and known != {current_scale}:
        measured_at = "、".join(f"{s:.4f}" for s in sorted(known))
        note = f"（倍率 {measured_at} のときに測ったログ）"
    else:
        note = ""
    return (f"実測÷表示 = {measured:.4f}{note}"
            f"（試行ごとのばらつき σ={sd(ratios) * 100:.2f}%）" if ratios else
            f"倍率 {fit['ratio']:.4f}")


def distance_result(rows, current_scale):
    """走った距離の倍率。表示はいまの kDistanceScale が掛かった後の値なので、掛け合わせる。"""
    fit = fit_scale(raw_pairs(rows, "shownMm", "actualMm", current_scale))
    if fit is None:
        return None
    return {
        "name": "kDistanceScale",
        "current": current_scale,
        "value": fit["ratio"],
        "unit": "倍",
        "n": fit["n"],
        "detail": scale_detail(rows, fit, "shownMm", "actualMm", current_scale),
        "residual": f"補正しても残る誤差は 1m あたり ±{fit['ratioSd'] * 1000:.0f}mm 程度",
        "warnings": scatter_warnings(fit, "距離"),
    }


def heading_result(rows, current_scale):
    """回った角度の倍率。距離と同じ考え方。"""
    fit = fit_scale(raw_pairs(rows, "shownDeg", "actualDeg", current_scale))
    if fit is None:
        return None
    return {
        "name": "kHeadingScale",
        "current": current_scale,
        "value": fit["ratio"],
        "unit": "倍",
        "n": fit["n"],
        "detail": scale_detail(rows, fit, "shownDeg", "actualDeg", current_scale),
        "residual": f"補正しても残る誤差は 90度あたり ±{fit['ratioSd'] * 90:.1f}度 程度",
        "warnings": scatter_warnings(fit, "角度"),
    }


def straightness_note(rows):
    """まっすぐ走れているかの確認。補正値は出さない（走りながら直しているので）。

    straight() は .straightByBoth（src/Moves.cpp）で走り出しの向きを保つ。左右のモータの
    差は走りながら打ち消されるので、ここで測るのは「保ててるか」だけ。保ててないなら
    出力で補うのではなく、ハードの取り付けか src/Moves.cpp の kStraightKp などを見る。
    """
    veers = []
    for r in rows:
        distance = r.get("actualMm") or r.get("shownMm") or r.get("cmdMm")
        if r.get("veerDeg") is None or not distance:
            continue
        veers.append(r["veerDeg"] * 1000.0 / distance)  # 1mあたりの曲がり [度]
    if not veers:
        return None

    average = mean(veers)
    text = (f"まっすぐさ: 1m走るごとに {average:+.1f}度 曲がっている"
            f"（{len(veers)}回ぶん。ばらつき σ={sd(veers):.1f}度）")
    if abs(average) < STRAIGHT_VEER_LIMIT_DEG:
        return text + "。straight() が向きを保てているので、直すところはない。"
    return (text + f"。1mで{STRAIGHT_VEER_LIMIT_DEG:.0f}度を超えているので、"
            "straight()（.straightByBoth）が向きを保ちきれていない。"
            "車輪やモータの取り付け、タイヤのへたり、src/Moves.cpp の kStraightKp を見直す"
            "（左右のパワーを固定でずらす補正は入れない。走りながら直すほうが確実）。")


def sonar_result(rows, current_bias):
    """untilClose が見る DISTL の読みのずれ [mm]。

    読みが真の距離に比例していない（倍率がずれている）ときや、読みそのものがばらつく
    ときは、足し算のずれでは直らないので、そのことを警告に入れる。
    """
    distl = [r for r in rows if r.get("mode", "DISTL") == "DISTL" and r.get("mean") is not None]
    traw = [r for r in rows if r.get("mode") == "TRAW" and r.get("mean") is not None]
    if not distl:
        return None

    errors = [r["trueMm"] - r["mean"] for r in distl]
    bias = mean(errors)
    warnings = []
    notes = []

    spread = max(r.get("sd", 0.0) for r in distl)
    if spread > SONAR_UNSTABLE_SD_MM:
        warnings.append(
            f"同じ場所を読んでいるのに読みが σ={spread:.0f}mm ばらついています。"
            "固定のずれを足しても直りません（doc/team/引き継ぎ_距離の信頼性判定.md）。"
        )

    # 2つ以上の距離で測っていれば、比例のずれ（倍率）と足し算のずれを分けて見る
    trues = sorted({r["trueMm"] for r in distl})
    if len(trues) >= 2:
        gain = fit_scale([(r["mean"], r["trueMm"]) for r in distl])["ratio"]
        notes.append(f"真の距離 ÷ 読み = {gain:.3f}")
        if abs(gain - 1.0) > SONAR_GAIN_TOLERANCE:
            warnings.append(
                f"読みが真の距離の {1.0 / gain:.3f} 倍になっています（比例してずれている）。"
                "足し算のずれだけでは、離れた距離で合いません。"
                "untilClose で使う距離のそばで測り直してください。"
            )
    else:
        notes.append("1つの距離でしか測っていないので、比例のずれ（倍率）は分かりません。"
                     "untilClose で使う距離に近いところで測ってください")

    if traw:
        traw_spread = max(r.get("max", 0.0) - r.get("min", 0.0) for r in traw)
        notes.append(f"TRAW（getRawDistance）は最大 {traw_spread:.0f}mm 振れている。"
                     "TRAWの距離は補正しない（存在の有無だけに使う。src/Moves.cpp の untilNear）")

    misses = sum(r.get("miss", 0) for r in distl)
    total = sum(r.get("n", 0) for r in distl) + misses
    if total and misses / total > 0.1:
        warnings.append(f"DISTLが読めなかった回数が {misses}/{total} あります。"
                        "弱いエコーを落としているので、置き方か向きを見直してください。")

    return {
        "name": "kSonarBiasMm",
        "current": current_bias,
        "value": bias,
        "unit": "mm",
        "n": len(distl),
        "detail": (f"真の距離 − 読み = {bias:+.1f}mm（試行ごとのばらつき σ={sd(errors):.1f}mm）"
                   + ("｜" + "｜".join(notes) if notes else "")),
        "residual": f"補正しても残る誤差は ±{max(spread, sd(errors)):.0f}mm 程度",
        "warnings": warnings,
    }


def current_values():
    """params/*.yml に入っている、いまの補正値。"""
    out = {}
    docs = {doc["path"]: doc for doc in gen.load_docs()}
    for key, (rel, name) in TARGETS.items():
        item = gen.params_of(docs[rel]).get(name)
        if item is None:
            raise CalibError(f"{rel} に {name} が見つかりません（yml から消えた？）")
        out[key] = float(item["value"])
    return out


def firmware_value(rel, name, default=None):
    """params/Calib.yml などに書いてある測定の設定を読む（画面の既定値に使う）。rel は yml のパス。"""
    try:
        doc = gen.load_doc(ROOT / rel)
    except gen.GenError:
        return default
    item = gen.params_of(doc).get(name)
    return float(item["value"]) if item and "value" in item else default


def results(data):
    """測定値 data から、補正値の提案と、補正値にしない確認（notes）を並べる。"""
    current = current_values()
    found = [
        ("distanceScale", distance_result(data.get("straight", []), current["distanceScale"])),
        ("headingScale", heading_result(data.get("spin", []), current["headingScale"])),
        ("sonarBiasMm", sonar_result(data.get("sonar", []), current["sonarBiasMm"])),
    ]
    out = []
    for key, result in found:
        if result is None:
            continue
        rel, name = TARGETS[key]
        result["key"] = key
        result["path"] = rel
        result["changed"] = abs(result["value"] - result["current"]) > 1e-9
        out.append(result)
    notes = [note for note in [straightness_note(data.get("straight", []))] if note]
    return {"results": out, "notes": notes, "current": current}


# ---------------------------------------------------------------- 保存 --


def load_measurements():
    if not STORE.exists():
        return {"venue": "", "straight": [], "spin": [], "sonar": [], "history": []}
    try:
        data = json.loads(STORE.read_text(encoding="utf-8"))
    except (OSError, ValueError) as e:
        raise CalibError(f"{STORE.name} を読めません（{e}）") from None
    for key in ("straight", "spin", "sonar", "history"):
        data.setdefault(key, [])
    data.setdefault("venue", "")
    return data


def save_measurements(data):
    """測定値を measurements.json へ。書き戻しの履歴（history）は消さない。"""
    keep = load_measurements()
    data = {k: v for k, v in data.items() if k != "history"}
    data["history"] = keep.get("history", [])
    STORE.write_text(json.dumps(data, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    return data


def apply_to_source(keys, data):
    """提案値のうち keys にあるものを src へ書き戻し、何をしたかを measurements.json に残す。"""
    computed = {r["key"]: r for r in results(data)["results"]}
    current = current_values()
    unknown = [k for k in keys if k not in computed]
    if unknown:
        raise CalibError(f"計算できていない値は書き戻せません: {', '.join(unknown)}")
    if not keys:
        raise CalibError("書き戻す値がありません")
    changes = []
    applied = {}
    for key in keys:
        rel, name = TARGETS[key]
        value = round(computed[key]["value"], 6)
        changes.append({"path": rel, "name": name, "value": f"{value}"})
        applied[name] = value
    saved = params.save(changes)

    # 測定したときの倍率を行に書き込んでおく（ログに scale が無い古い行のため）。
    # これが無いと、書き戻したあとに同じ行を計算し直したとき倍率を二重に掛けてしまう。
    before = {"distanceScale": ("straight", current["distanceScale"]),
              "headingScale": ("spin", current["headingScale"])}
    for key in keys:
        if key in before:
            table, was = before[key]
            for row in data.get(table, []):
                if row.get("scale") is None:
                    row["scale"] = was

    store = save_measurements(data)
    store["history"].append({
        "at": datetime.now(timezone.utc).astimezone().isoformat(timespec="seconds"),
        "venue": data.get("venue", ""),
        "applied": applied,
    })
    STORE.write_text(json.dumps(store, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    return {"saved": saved, "applied": applied}


# ---------------------------------------------------------------- 画面 --


def report(data=None):
    """端末に計算結果を出す（--report）。"""
    data = data or load_measurements()
    model = results(data)
    if not model["results"] and not model["notes"]:
        print("測定値がありません。make calib の画面で走行体のログを貼ってください"
              f"（測定値の置き場所: {STORE.relative_to(ROOT)}）。")
        return
    for note in model["notes"]:
        print(note)
    for r in model["results"]:
        mark = "→" if r["changed"] else "＝"
        print(f"{r['name']:<22} {r['current']:.4f} {mark} {r['value']:.4f} {r['unit']}"
              f"  （{r['n']}回）")
        print(f"  {r['detail']}")
        print(f"  {r['residual']}")
        for w in r["warnings"]:
            print(f"  ⚠ {w}")


class Handler(BaseHTTPRequestHandler):
    token = ""

    def log_message(self, fmt, *args):
        pass  # アクセスログは出さない（端末が埋まるため）

    def send_json(self, status, body):
        raw = json.dumps(body, ensure_ascii=False).encode("utf-8")
        self.send_response(status)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(raw)))
        self.end_headers()
        self.wfile.write(raw)

    def send_html(self, path):
        html = path.read_text(encoding="utf-8").replace("__TOKEN__", self.token)
        raw = html.encode("utf-8")
        self.send_response(HTTPStatus.OK)
        self.send_header("Content-Type", "text/html; charset=utf-8")
        self.send_header("Content-Length", str(len(raw)))
        self.end_headers()
        self.wfile.write(raw)

    def do_GET(self):
        if self.path in ("/sheet", "/sheet.html"):
            self.send_html(HERE / "sheet.html")  # A4の型紙（ブラウザから等倍で印刷する）
        elif self.path in ("/", "/index.html"):
            self.send_html(HERE / "index.html")
        elif self.path == "/api/state":
            data = load_measurements()
            self.send_json(HTTPStatus.OK, {"data": data, **results(data)})
        else:
            self.send_error(HTTPStatus.NOT_FOUND)

    def do_POST(self):
        if self.path not in ("/api/parse", "/api/compute", "/api/save", "/api/apply"):
            self.send_error(HTTPStatus.NOT_FOUND)
            return
        # 他のサイトから params/*.yml を書き換えられないよう、このページに埋めた合言葉を確かめる
        if self.headers.get("X-Calib-Token") != self.token:
            self.send_json(HTTPStatus.FORBIDDEN, {"error": "ページを開き直してください"})
            return
        try:
            length = int(self.headers.get("Content-Length", "0"))
            body = json.loads(self.rfile.read(length).decode("utf-8")) if length else {}
            data = body.get("data", {})
            if self.path == "/api/parse":
                parsed = parse_log(body.get("log", ""))
                data = {**data,
                        "straight": merge_rows(data.get("straight", []), parsed["straight"],
                                               ["actualMm"]),
                        "spin": merge_rows(data.get("spin", []), parsed["spin"], ["actualDeg"]),
                        "sonar": parsed["sonar"]}
                self.send_json(HTTPStatus.OK, {"data": data, **results(data)})
            elif self.path == "/api/compute":
                self.send_json(HTTPStatus.OK, {"data": data, **results(data)})
            elif self.path == "/api/save":
                saved = save_measurements(data)
                print(f"測定値を保存: {STORE.relative_to(ROOT)}", flush=True)
                self.send_json(HTTPStatus.OK, {"data": saved, **results(saved)})
            else:
                done = apply_to_source(body.get("keys", []), data)
                print("書き戻し: " + ", ".join(f"{k} = {v}" for k, v in done["applied"].items()),
                      flush=True)
                self.send_json(HTTPStatus.OK, {**done, **results(load_measurements()),
                                               "data": load_measurements()})
        except (CalibError, params.ParamError, ValueError, KeyError) as e:
            self.send_json(HTTPStatus.BAD_REQUEST, {"error": str(e)})


def main():
    parser = argparse.ArgumentParser(description="実機の誤差から補正値を計算して params/*.yml へ書き戻す")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8767)
    parser.add_argument("--no-browser", action="store_true", help="ブラウザを自動で開かない")
    parser.add_argument("--report", action="store_true", help="画面を出さず、計算結果を端末に出す")
    args = parser.parse_args()

    if args.report:
        report()
        return

    Handler.token = secrets.token_hex(16)
    try:
        server = ThreadingHTTPServer((args.host, args.port), Handler)
    except OSError as e:
        sys.exit(f"ポート {args.port} を使えません（{e}）。"
                 "CALIB_PORT=8768 make calib のように変えてください")

    url = f"http://localhost:{args.port}/"
    print(f"誤差のキャリブレーション: {url} をブラウザで開いてください（終了は Ctrl+C）", flush=True)
    if not args.no_browser:
        webbrowser.open(url)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print()


if __name__ == "__main__":
    main()
