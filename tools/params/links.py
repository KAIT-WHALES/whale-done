"""値がどの区間の、どの書き方（.untilMm / .turnTo …）で使われているかを、ソースの文字列から調べる。

make params の画面で「この値はどこの話か」を地図の上に描くのに使う。コンパイラは使わず、
次の3つだけを見る。

- 台本の `plan.step("名前")...;` の並び（区間の名前と、呼んでいる書き方と、その引数）
- 関数・ラムダ・定数の定義（`bool touchedLine() {...}`、`auto deadlineOver = [] {...};`、
  `Step& Step::turnTo(...) {...}` など）。引数に書いた名前をたどって、中で使っている値まで広げる
- `snprintf(turnName, ..., "R%d_..._向き", ...)` のような、実行時に決まる区間の名前（正規表現にする）
"""

import re

IDENT = re.compile(r"[A-Za-z_]\w*")
KEYWORDS = {"if", "for", "while", "switch", "catch", "return", "sizeof", "else", "do"}
CALL_OPEN = re.compile(r"\b([A-Za-z_]\w*)\s*\(")
BODY_OPEN = re.compile(r"\s*(?:const\s*)?(?:override\s*)?(?:->\s*[\w:&<>]+\s*)?\{")
LAMBDA_DEF = re.compile(r"\bauto\s+([A-Za-z_]\w*)\s*=\s*\[[^\]]*\]\s*(?:\([^)]*\))?\s*(?:mutable\s*)?(?:->\s*\w+\s*)?\{")
CONST_DEF = re.compile(r"\bconstexpr\s+[\w:<>]+\s+([A-Za-z_]\w*)\s*=\s*([^;]*);")
# 関数の中の変数（const int scanPower = ... ; const std::vector<Point> route = ... ;）
VAR_DEF = re.compile(r"\b(?:const\s+)?(?:auto|int|double|bool|float|[A-Z]\w*|std::[\w:<>]+)\s+([A-Za-z_]\w*)\s*=\s*([^;{]*);")
SNPRINTF = re.compile(r'snprintf\(\s*([A-Za-z_]\w*)\s*,[^,]*,\s*"((?:[^"\\]|\\.)*)"')


def strip_comments(text):
    """コメントを空白にする（文字列の中の // は残す）"""
    out, i, n = [], 0, len(text)
    while i < n:
        c = text[i]
        if c == '"':
            j = i + 1
            while j < n and text[j] != '"':
                j += 2 if text[j] == "\\" else 1
            out.append(text[i:j + 1])
            i = j + 1
        elif text.startswith("//", i):
            j = text.find("\n", i)
            j = n if j < 0 else j
            out.append(" " * (j - i))
            i = j
        elif text.startswith("/*", i):
            j = text.find("*/", i + 2)
            j = n if j < 0 else j + 2
            out.append(re.sub(r"[^\n]", " ", text[i:j]))
            i = j
        else:
            out.append(c)
            i += 1
    return "".join(out)


def matching(text, i):
    """text[i] の括弧に対応する閉じ括弧の位置"""
    pairs = {"(": ")", "[": "]", "{": "}"}
    stack = [pairs[text[i]]]
    j = i + 1
    while j < len(text) and stack:
        c = text[j]
        if c == '"':
            j += 1
            while j < len(text) and text[j] != '"':
                j += 2 if text[j] == "\\" else 1
        elif c in pairs:
            stack.append(pairs[c])
        elif c == stack[-1]:
            stack.pop()
        j += 1
    return j - 1


def definitions(text, with_vars=False):
    """名前 → 中身（関数の本体・ラムダの本体・定数の式。with_vars なら関数の中の変数も）"""
    defs = {}

    def add(name, body):
        defs[name] = defs.get(name, "") + " " + body

    for m in CALL_OPEN.finditer(text):
        if m.group(1) in KEYWORDS:
            continue
        close = matching(text, m.end() - 1)
        # 引数に [ があるのは until([...]() {...}) のような呼び出し（ラムダを渡している）で、定義ではない
        if "[" in text[m.end():close]:
            continue
        body = BODY_OPEN.match(text, close + 1)
        if body:
            add(m.group(1), text[body.end():matching(text, body.end() - 1)])
    for m in LAMBDA_DEF.finditer(text):
        add(m.group(1), text[m.end():matching(text, m.end() - 1)])
    for m in CONST_DEF.finditer(text):
        add(m.group(1), m.group(2))
    if with_vars:
        for m in VAR_DEF.finditer(text):
            if m.group(1) not in defs:
                add(m.group(1), m.group(2))
    return defs


def expand(text, defs, wanted, _seen=None):
    """text に出てくる名前と、そこから定義をたどって届く名前のうち wanted に入るもの"""
    seen = set() if _seen is None else _seen
    found = set()
    for name in IDENT.findall(text):
        if name in wanted:
            found.add(name)
        if name in defs and name not in seen:
            seen.add(name)
            found |= expand(defs[name], defs, wanted, seen)
    return found


def calls(chain):
    """区間の書き方の並び [(書き方, 引数の文字列)]"""
    out, i = [], 0
    while True:
        m = re.compile(r"\.\s*([A-Za-z_]\w*)\s*\(").search(chain, i)
        if not m:
            return out
        end = matching(chain, m.end() - 1)
        out.append((m.group(1), chain[m.end():end]))
        i = end + 1


def step_chains(text):
    """台本の区間 [{"label", "pattern", "calls"}]。label は画面に出す名前、pattern はログの名前と照らす正規表現"""
    formats = {m.group(1): m.group(2) for m in SNPRINTF.finditer(text)}
    out = []
    for m in re.finditer(r"\bplan\.step\(", text):
        open_at = m.end() - 1
        close = matching(text, open_at)
        arg = text[open_at + 1:close].strip()
        # 区間の終わり（深さ0の ;）まで
        j, depth = close + 1, 0
        while j < len(text):
            c = text[j]
            if c in "([{":
                j = matching(text, j)
            elif c == ";":
                break
            j += 1
        if arg.startswith('"'):
            label = arg.strip('"')
            pattern = "^" + re.escape(label) + "$"
        elif arg in formats:
            label = formats[arg]
            pattern = "^" + re.sub(r"%[ds]", lambda f: r"\d+" if f.group(0) == "%d" else ".+?",
                                   re.escape(formats[arg]).replace(r"\%", "%")) + "$"
        else:
            label, pattern = arg, ".*"
        out.append({"label": label, "pattern": pattern, "calls": calls(text[close + 1:j])})
    return out


def find_links(sources, param_names):
    """sources = {パス: 中身}、param_names = {パス: [値の名前]}。

    返り値は {"params": {(パス, 名前): [{"step", "pattern", "method"}]},
             "steps": [{"file", "label", "pattern", "params": [{"path", "name", "method"}]}]}
    """
    texts = {path: strip_comments(t) for path, t in sources.items()}
    defs = {}
    for path, t in texts.items():
        if path.startswith("tools/"):
            continue  # シミュレータは実機のプログラムではない（World::step などと名前がぶつかる）
        for name, body in definitions(t).items():
            defs[name] = defs.get(name, "") + " " + body

    owner = {}  # 値の名前 → パス（同じ名前が複数あれば台本のほうを優先して、その区間の中で解決する）
    for path, names in param_names.items():
        for name in names:
            owner.setdefault(name, []).append(path)
    wanted = set(owner)

    # src/Moves.cpp などにある Step の書き方が、中で使っている値（例: turnTo → kTurnBrake）
    method_params = {}

    def params_of_method(method):
        if method not in method_params:
            method_params[method] = expand(defs.get(method, ""), defs, wanted, {method})
        return method_params[method]

    links = {}
    steps = []
    for path, text in texts.items():
        if not path.startswith("src/Plans/"):
            continue
        local = definitions(text, with_vars=True)  # この台本の中の定義を優先する（無名名前空間の同名の値など）
        scoped = dict(defs)
        scoped.update(local)
        for chain in step_chains(text):
            used = []
            for method, args in chain["calls"]:
                names = expand(args, scoped, wanted) | params_of_method(method)
                for name in sorted(names):
                    paths = owner[name]
                    p = path if path in paths else paths[0]
                    entry = {"path": p, "name": name, "method": method}
                    if entry not in used:
                        used.append(entry)
                        links.setdefault((p, name), []).append(
                            {"step": chain["label"], "pattern": chain["pattern"], "method": method, "file": path})
            steps.append({"file": path, "label": chain["label"], "pattern": chain["pattern"], "params": used})
    return {"params": links, "steps": steps}
