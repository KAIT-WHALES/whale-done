#!/usr/bin/env python3
"""走行シミュレータのビルドと実行。

実機のコード（app.cpp と src/ の全部）を、SPIKE API だけ偽物（tools/sim/fake/）に差し替えて
PCの g++ でビルドし、コース画像の上で走らせる。結果は走行体の軌跡とログ（JSON）。

    make sim                                  # スタートから走らせて、区間ごとの結果を表示する
    python3 tools/sim/sim.py --start sumo     # 団子の青（相撲の始まり）から
    python3 tools/sim/sim.py --json > t.json  # 軌跡を JSON で出す

make params の画面の「走行シミュレーション」も、ここを呼んでいる。
"""

import argparse
import concurrent.futures
import gzip
import json
import os
import re
import shutil
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
SIM = ROOT / "tools" / "sim"
OUT = ROOT / "build" / "sim"
sys.path.insert(0, str(ROOT / "tools" / "params"))
import gen  # noqa: E402  params/*.yml から実機で合わせる値のヘッダを作る

COURSE_WIDTH_MM = 5460.0

# 開始位置。カラーセンサを置く点 (x, y) [mm] と向き [度]（0=右、90=上）。Lコースの値で、
# Rコースは左右を反転する。座標は tools/sim/course/course.png（1画素=2mm）の上のもの。
# rally は「青エリアの前の青線」の上（コース資料でラリー座標(2237.3,1051.8)＝画像y2590）。
# src/Plans/Rally.cpp の kStartPointL と同じ点なので、動かすときは両方そろえる。
PRESETS = {
    "start": {"label": "スタート", "pose": (2519, 330, -90)},
    "lap": {"label": "LAPの青（デリバリーの始まり）", "pose": (319, 2609, -90)},
    "rally": {"label": "ラリー場の右ライン（デリバリーの終わり）", "pose": (2237, 2590, 90)},
    "sumo": {"label": "団子の青（相撲の始まり）", "pose": (907, 2269, 90)},
    # ビーチフラッグス（走行ラインの無い直進コース）。ゴールライン（西へ4000mm先。
    # BEACHFLAGS_GOAL_MM）が場に収まるよう、右端近くで東を向いて置く。
    # 1区間目の逆転旋回（turnTo(180)）で西へ向き直る。
    "beachflags": {"label": "ビーチフラッグス開始位置", "pose": (5200, 1800, 0)},
}

# ラリー場（Lコース）の横の範囲。相撲の右ラインからコース右端側のラインまで [mm]
RALLY_X_RANGE = (907, 2237)

# 格子(G1-1)のコース画像上の実座標 [mm]（course.png から実測。列の間隔はdoc/rally.mdの
# 実測値=250mmと一致し、キャリブレーションが合っていることの裏付けになっている）。
# rallyroute と同じコース左下原点の座標を使う。画像上の全体座標へ移すのはここだけ。
RALLY_FIELD_MM = 2730.0
# 画像の高さ[mm]（1821画素×2）。コースの下端が画像の下端に合っているので、
# ラリーの座標（左下原点・Y上向き）から画像の座標へはこの高さで折り返す。
# 規約のフィールド高さ3630ではなく画像の高さを使う（12mmずれて、団子マーカーの
# 上に乗るような近い判断を間違える）。
RALLY_FIELD_HEIGHT_MM = 3642.0

# 置いておくボトル（Lコース）。キャリーボトルはピックアップポジション（LAPの下の灰色の点）、
# 力士ボトルは灰色の円の中。色と位置は画面で変えられる。
DEFAULT_BOTTLES = [
    {"name": "キャリーボトル", "x": 319, "y": 2835, "r": 33, "color": "blue"},
    {"name": "力士ボトル", "x": 640, "y": 1900, "r": 33, "color": "black"},
]

# ビーチフラッグスの競技規定: スタートラインから4000mm先がゴールライン（直進のみ、線は無い）。
# フラッグ（ボトル）はそのゴールライン上に置かれる。src/Plans/BeachFlags.cpp 側は
# kToStringMm・kMaxFromStringMm で実機を調整する値として刻んでいるが、それとは別に
# ここではルールどおり「開始位置から4000mm」で置く（開始位置がずれてもここは崩れない）。
BEACHFLAGS_GOAL_MM = 4000.0

# 既定では開始位置の正面（ゴールラインの中央）に置く（実際の左右位置は競技直前まで
# 分からないので、探索区間を試すときは y をずらして呼ぶ）。
# 紐の障害物はランダムな位置に置かれ台本の動きに影響しないため、シミュレータでは配置しない。
BEACHFLAGS_BOTTLES = [
    {"name": "ビーチフラッグのボトル",
     "x": PRESETS["beachflags"]["pose"][0] - BEACHFLAGS_GOAL_MM,
     "y": PRESETS["beachflags"]["pose"][1], "r": 33, "color": "red"},
]

# app.cpp の最初の台本から、ふさわしい開始位置とボトル配置を選ぶ
FIRST_PLAN_START = {"Lap": "start", "BottleCarry": "lap", "Rally": "rally", "Sumo": "sumo",
                     "BeachFlags": "beachflags"}
BOTTLES_FOR_PLAN = {"BeachFlags": BEACHFLAGS_BOTTLES}


class SimError(RuntimeError):
    pass


def mirror_x(x):
    return COURSE_WIDTH_MM - x


def start_pose(name, course):
    x, y, deg = PRESETS[name]["pose"]
    return (x, y, deg) if course == "L" else (mirror_x(x), y, 180 - deg)


def default_bottles(course, plans=None):
    base = BOTTLES_FOR_PLAN.get(plans[0], DEFAULT_BOTTLES) if plans else DEFAULT_BOTTLES
    out = []
    for b in base:
        b = dict(b)
        if course == "R":
            b["x"] = mirror_x(b["x"])
        out.append(b)
    return out


PLAN_CALL = re.compile(r"^(\s*)kait::make(\w+)Plan\(plan\);", re.MULTILINE)


def app_plans(app_text=None):
    """app.cpp で組み立てている台本の名前（書いてある順。コメントアウトしたものは除く）"""
    if app_text is None:
        app_text = (ROOT / "app.cpp").read_text(encoding="utf-8")
    return [m.group(2) for m in PLAN_CALL.finditer(app_text)]


def start_for(plans):
    return FIRST_PLAN_START.get(plans[0], "start") if plans else "start"


def resolve_plans(requested=None, app_text=None):
    """app.cpp にある台本のうち、実際に走らせるもの（順序どおり）。
    requested を省略すると app.cpp のとおり全部。"""
    all_plans = app_plans(app_text)
    return [p for p in all_plans if requested is None or p in requested]


def only_plans(app_text, keep):
    """app.cpp のうち keep に無い台本の呼び出しをコメントにした中身（シミュレータ用の写しだけ変える）"""
    return PLAN_CALL.sub(lambda m: m.group(0) if m.group(2) in keep else m.group(1) + "// " + m.group(0).lstrip(),
                         app_text)


# ---------------------------------------------------------------- ビルド --


def work_files():
    """シミュレータに要るファイル（リポジトリからの相対パス）"""
    files = [Path("app.cpp"), Path("app.h")]
    for base in (ROOT / "src", SIM):
        for p in base.rglob("*"):
            if p.suffix in (".cpp", ".hpp", ".h") and p.is_file():
                files.append(p.relative_to(ROOT))
    return files


def sync_work(overrides=None):
    """build/sim/work/ にソースを写す（overrides = {相対パス: 中身} で保存前の値を試せる）。
    中身が同じファイルは書かないので、変わったファイルだけが再コンパイルされる。"""
    overrides = overrides or {}
    work = OUT / "work"
    wanted = set()
    for rel in work_files():
        wanted.add(rel.as_posix())
        dest = work / rel
        data = overrides[rel.as_posix()].encode("utf-8") if rel.as_posix() in overrides else (ROOT / rel).read_bytes()
        if not dest.exists() or dest.read_bytes() != data:
            dest.parent.mkdir(parents=True, exist_ok=True)
            dest.write_bytes(data)
    # 消えたファイルは消す（古い台本が残ってリンクされないように）
    if work.exists():
        for p in work.rglob("*"):
            if p.is_file() and p.relative_to(work).as_posix() not in wanted:
                p.unlink()
    return work


def sources(work):
    srcs = [work / "app.cpp", work / "tools/sim/World.cpp", work / "tools/sim/main.cpp"]
    for p in sorted((work / "src").rglob("*.cpp")):
        if p.name != "Calibration.cpp":  # ボタンで測る代わりに main.cpp の calibrate() を使う
            srcs.append(p)
    return srcs


def needs_build(obj, dep):
    if not obj.exists() or not dep.exists():
        return True
    text = dep.read_text(encoding="utf-8", errors="replace").replace("\\\n", " ")
    files = text.split(":", 1)[1].split() if ":" in text else []
    t = obj.stat().st_mtime
    return any(not Path(f).exists() or Path(f).stat().st_mtime > t for f in files)


def build(overrides=None):
    """ビルドして実行ファイルのパスを返す。失敗したら SimError（g++ のエラーつき）。"""
    cxx = os.environ.get("CXX", "g++")
    if shutil.which(cxx) is None:
        raise SimError(f"{cxx} が見つかりません（シミュレータはPCの g++ でビルドします）")
    try:
        gen.generate()  # params/*.yml → src/generated/ ・ tools/sim/generated/
    except gen.GenError as e:
        raise SimError(f"params/*.yml が読めません: {e}") from None
    work = sync_work(overrides)
    objdir = OUT / "obj"
    objdir.mkdir(parents=True, exist_ok=True)
    flags = ["-std=gnu++17", "-O1", "-w",
             "-I", str(work / "tools/sim/fake"), "-I", str(work / "src"), "-I", str(work),
             "-I", str(work / "tools/sim")]

    def compile_one(src):
        name = src.relative_to(work).as_posix().replace("/", "__")
        obj = objdir / (name + ".o")
        dep = objdir / (name + ".d")
        if needs_build(obj, dep):
            r = subprocess.run([cxx, *flags, "-MMD", "-MF", str(dep), "-c", str(src), "-o", str(obj)],
                               capture_output=True, text=True)
            if r.returncode != 0:
                return None, r.stderr.replace(str(work) + "/", "")
        return obj, ""

    with concurrent.futures.ThreadPoolExecutor(max_workers=os.cpu_count() or 4) as pool:
        results = list(pool.map(compile_one, sources(work)))
    errors = [e for _, e in results if e]
    if errors:
        raise SimError("ビルドできませんでした:\n" + "\n".join(errors)[:4000])

    exe = OUT / "whale-sim"
    objs = [o for o, _ in results]
    if not exe.exists() or any(o.stat().st_mtime > exe.stat().st_mtime for o in objs):
        r = subprocess.run([cxx, *[str(o) for o in objs], "-o", str(exe)], capture_output=True, text=True)
        if r.returncode != 0:
            raise SimError("リンクできませんでした:\n" + r.stderr[:4000])
    return exe


def course_map():
    src = SIM / "course" / "course.ppm.gz"
    dest = OUT / "course.ppm"
    if not dest.exists() or dest.stat().st_mtime < src.stat().st_mtime:
        OUT.mkdir(parents=True, exist_ok=True)
        with gzip.open(src, "rb") as f:
            dest.write_bytes(f.read())
    return dest


def rally_gates():
    """ETラリーのゲート配置（src/Plans/Rally.cpp の kGates）を、L/R両方、コース画像上の
    実座標[mm]で返す。実機・シミュレータの状態によらず決まる値なので、走らせなくてよい
    （--print-gates は main_task を呼ばない。build() だけ済んでいれば軽い）。"""
    exe = build()
    r = subprocess.run([str(exe), "--print-gates"], capture_output=True, text=True, timeout=30)
    if r.returncode != 0:
        raise SimError("ゲート配置を取れませんでした:\n" + (r.stderr or r.stdout)[-4000:])
    local = json.loads(r.stdout)
    out = {}
    for course, gates in local.items():
        def course_xy(point):
            x, y = point
            if course == "R":
                x += RALLY_FIELD_MM
            return [x, RALLY_FIELD_HEIGHT_MM - y]
        out[course] = [{"order": g["order"], "color": g["color"],
                        "leg1": course_xy(g["leg1"]),
                        "leg2": course_xy(g["leg2"])} for g in gates]
    return out


# ---------------------------------------------------------------- 実行 --


def run(course="L", start=None, bottles=None, max_sec=180, overrides=None, plans=None):
    """シミュレーションして結果（dict）を返す。

    start はプリセット名か (x, y, 向き)。省略すると走らせる最初の台本から選ぶ。
    plans は走らせる台本の名前（app.cpp にあるものから選ぶ。省略すると app.cpp のとおり全部）。
    overrides = {相対パス: 中身} で、保存前の値を試せる。
    """
    overrides = dict(overrides or {})
    app_text = overrides.get("app.cpp") or (ROOT / "app.cpp").read_text(encoding="utf-8")
    all_plans = app_plans(app_text)
    plans = resolve_plans(plans, app_text)
    if plans != all_plans:
        overrides["app.cpp"] = only_plans(app_text, set(plans))
    exe = build(overrides)
    start = start or start_for(plans)
    pose = start_pose(start, course) if isinstance(start, str) else tuple(start)
    bottles = default_bottles(course, plans) if bottles is None else bottles
    cmd = [str(exe), "--map", str(course_map()), "--course", course,
           "--start", ",".join(str(v) for v in pose), "--max-sec", str(max_sec)]
    for b in bottles:
        cmd += ["--bottle", f"{b['name']},{b['x']},{b['y']},{b['r']},{b['color']}"]
    r = subprocess.run(cmd, capture_output=True, text=True, timeout=120)
    if r.returncode != 0:
        raise SimError("シミュレータが止まりました:\n" + (r.stderr or r.stdout)[-4000:])
    result = json.loads(r.stdout)
    result["meta"]["start"] = start if isinstance(start, str) else "custom"
    result["meta"]["startPose"] = pose
    result["meta"]["bottleSetup"] = bottles
    result["meta"]["plans"] = plans
    return result


def steps_of(result):
    """ログから区間ごとの結果（開始・終了の時刻と理由）を取り出す。"""
    steps, open_steps = [], {}
    for t, line in result["log"]:
        m = re.match(r"^\[(.+?)\] (開始|終了: (.*)|(skipIf.*|終了条件がない.*))$", line)
        if not m:
            continue
        name = m.group(1)
        if m.group(2) == "開始":
            open_steps[name] = {"name": name, "start": t, "end": None, "reason": None}
            steps.append(open_steps[name])
        elif m.group(3) is not None:
            s = open_steps.pop(name, None)
            if s:
                s["end"], s["reason"] = t, m.group(3)
        else:
            steps.append({"name": name, "start": t, "end": t, "reason": "飛ばした", "skipped": True})
    return steps


def main():
    parser = argparse.ArgumentParser(description="台本をPCで走らせる（コース画像の上のシミュレーション）")
    parser.add_argument("--course", choices=["L", "R"], default="L")
    parser.add_argument("--plans", help="走らせる台本（例: Sumo,Goal。省略時は app.cpp のとおり全部）")
    parser.add_argument("--start", choices=list(PRESETS), help="開始位置（省略時は最初の台本から選ぶ）")
    parser.add_argument("--carry-color", choices=["red", "blue", "yellow"], default="blue")
    parser.add_argument("--max-sec", type=float, default=180)
    parser.add_argument("--json", action="store_true", help="軌跡を JSON で出す")
    args = parser.parse_args()

    plans = resolve_plans(args.plans.split(",") if args.plans else None)
    bottles = default_bottles(args.course, plans)
    if bottles and bottles[0]["name"] == DEFAULT_BOTTLES[0]["name"]:  # キャリーボトルのときだけ色を選べる
        bottles[0]["color"] = args.carry_color
    try:
        result = run(args.course, args.start, bottles, args.max_sec, plans=plans)
    except SimError as e:
        sys.exit(str(e))
    if args.json:
        json.dump(result, sys.stdout, ensure_ascii=False)
        return
    for s in steps_of(result):
        end = "…" if s["end"] is None else f"{s['end']:6.2f}s"
        print(f"{s['start']:6.2f}s → {end}  {s['name']}  {s['reason'] or '（終わらなかった）'}")
    print(f"結果: {result['meta']['end']}")


if __name__ == "__main__":
    main()
