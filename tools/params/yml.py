"""params/*.yml を読み書きする。標準ライブラリだけで動かすため、YAMLの一部だけを扱う。

読み書きできるのは次の書き方だけ。PyYAML は要らないが、書いたものは PyYAML でもそのまま読める。

    file: src/Plans/Lap.cpp     # 数 / true・false / null / "文字列" / そのままの文字列
    groups:                     # 入れ子は下にインデントして続ける
      - params:                 # 並びは「- 」で始める
          - name: kLapEnd1Mm
            note: |             # 複数行の文字列は | のあとにインデントして続ける
              1行目
              2行目

扱わないもの: フロー記法（{a: 1} / [1, 2]）、アンカー(&/*)、複数ドキュメント(---)、
タブによるインデント、記号を含むキー。これらを書くと YmlError になる。
"""

import json
import re

KEY = re.compile(r"[A-Za-z_][A-Za-z0-9_.-]*")
INT = re.compile(r"[+-]?\d+")
FLOAT = re.compile(r"[+-]?(\d+\.\d*|\.\d+|\d+)([eE][+-]?\d+)?")


class YmlError(ValueError):
    pass


# ---------------------------------------------------------------- 読み取り --


def unquote(s):
    """引用符つきの文字列を1つ読み、(中身, 残り) を返す。引用符で始まっていなければ None。"""
    if not s or s[0] not in "\"'":
        return None
    quote = s[0]
    i = 1
    while i < len(s):
        if s[i] == "\\" and quote == '"':
            i += 2
            continue
        if s[i] == quote:
            body = s[:i + 1]
            text = json.loads(body) if quote == '"' else body[1:-1]
            return text, s[i + 1:]
        i += 1
    raise YmlError(f"引用符が閉じていません: {s}")


def scalar(s, lineno):
    """1行に書かれた値を Python の値にする。"""
    s = s.strip()
    quoted = unquote(s)
    if quoted is not None:
        text, rest = quoted
        rest = rest.strip()
        if rest and not rest.startswith("#"):
            raise YmlError(f"{lineno}行目: 引用符のあとに余分な文字があります: {rest}")
        return text
    s = re.split(r"\s+#", s, maxsplit=1)[0].strip()  # 行末のコメントを落とす
    if s in ("", "null", "~"):
        return None
    if s in ("true", "True"):
        return True
    if s in ("false", "False"):
        return False
    if INT.fullmatch(s):
        return int(s)
    if FLOAT.fullmatch(s):
        return float(s)
    return s


class _Reader:
    def __init__(self, text):
        self.lines = text.replace("\r\n", "\n").split("\n")
        self.i = 0

    def peek(self):
        """次の「意味のある行」 (インデント, 中身, 行番号)。無ければ None。"""
        while self.i < len(self.lines):
            line = self.lines[self.i]
            body = line.strip()
            if not body or body.startswith("#"):
                self.i += 1
                continue
            indent = len(line) - len(line.lstrip(" "))
            if "\t" in line[:indent]:
                raise YmlError(f"{self.i + 1}行目: インデントにタブは使えません")
            if body.startswith("---") or body.startswith("&") or body.startswith("*"):
                raise YmlError(f"{self.i + 1}行目: この書き方は読めません: {body}")
            return indent, line[indent:].rstrip(), self.i + 1
        return None

    # -- 値 --

    def node(self, indent):
        """indent 桁から始まる値（mapping / 並び / スカラ）を読む。"""
        head = self.peek()
        if head is None or head[0] != indent:
            return None
        content = head[1]
        if content == "-" or content.startswith("- "):
            return self.sequence(indent)
        if self.split_key(content) is not None:
            return self.mapping(indent)
        self.i += 1
        return scalar(content, head[2])

    def split_key(self, content):
        """「キー: 残り」なら (キー, 残り)。そうでなければ None。"""
        m = KEY.match(content)
        if not m:
            return None
        rest = content[m.end():]
        if not rest.startswith(":") or (len(rest) > 1 and rest[1] not in " \t"):
            return None
        return m.group(0), rest[1:].strip()

    def mapping(self, indent):
        out = {}
        while True:
            head = self.peek()
            if head is None or head[0] < indent:
                return out
            if head[0] > indent:
                raise YmlError(f"{head[2]}行目: インデントがそろっていません")
            pair = self.split_key(head[1])
            if pair is None:
                raise YmlError(f"{head[2]}行目: 「キー: 値」の形ではありません: {head[1]}")
            key, rest = pair
            if key in out:
                raise YmlError(f"{head[2]}行目: {key} が二重にあります")
            self.i += 1
            out[key] = self.value(rest, indent, head[2])

    def value(self, rest, indent, lineno):
        if rest.startswith("|"):
            return self.block(rest, indent, lineno)
        if rest:
            return scalar(rest, lineno)
        head = self.peek()
        if head is None or head[0] < indent:
            return None
        if head[0] == indent:  # 並びはキーと同じ桁に書いてよい
            return self.sequence(indent) if head[1].startswith("-") else None
        return self.node(head[0])

    def sequence(self, indent):
        """「- 」で始まる並び。- のあとに書いた中身は、その桁から始まる値として読む。"""
        out = []
        while True:
            head = self.peek()
            if head is None or head[0] < indent:
                return out
            if head[0] > indent:
                raise YmlError(f"{head[2]}行目: インデントがそろっていません")
            if head[1] != "-" and not head[1].startswith("- "):
                return out
            body = head[1][1:]
            inner = indent + 1 + (len(body) - len(body.lstrip(" ")))
            body = body.strip()
            if not body:
                self.i += 1
                nested = self.peek()
                out.append(self.node(nested[0]) if nested and nested[0] > indent else None)
                continue
            # 「- name: kFoo」は「（inner桁）name: kFoo」と書いたのと同じに扱う
            self.lines[self.i] = " " * inner + body
            out.append(self.node(inner))

    def block(self, marker, indent, lineno):
        """| で始まる複数行の文字列。| は末尾に改行1つ、|- は改行なし。"""
        chomp = marker[1:].strip()
        if chomp not in ("", "-"):
            raise YmlError(f"{lineno}行目: 読めない書き方です: {marker}")
        body, base = [], None
        while self.i < len(self.lines):
            line = self.lines[self.i]
            if not line.strip():
                body.append("")
                self.i += 1
                continue
            width = len(line) - len(line.lstrip(" "))
            if width <= indent:
                break
            if base is None:
                base = width
            if width < base:
                break
            body.append(line[base:].rstrip())
            self.i += 1
        while body and not body[-1]:
            body.pop()
        text = "\n".join(body)
        return text if chomp == "-" else (text + "\n" if text else "")


def load(text):
    """YAMLの文字列を Python の値にする。"""
    reader = _Reader(text)
    head = reader.peek()
    if head is None:
        return None
    out = reader.node(head[0])
    rest = reader.peek()
    if rest is not None:
        raise YmlError(f"{rest[2]}行目: 読み残しがあります: {rest[1]}")
    return out


# ---------------------------------------------------------------- 書き出し --


def scalar_text(value):
    if value is None:
        return "null"
    if value is True:
        return "true"
    if value is False:
        return "false"
    if isinstance(value, int):
        return str(value)
    if isinstance(value, float):
        # 40.0 を 40 と書かない（読み直したとき int になってしまう）
        return repr(value)
    return json.dumps(str(value), ensure_ascii=False)


def dump(data, indent=0):
    """Python の値を、load() で読み直せる YAML にする。"""
    pad = " " * indent
    out = []
    if isinstance(data, dict):
        for key, value in data.items():
            if not KEY.fullmatch(str(key)):
                raise YmlError(f"キーに使えない名前です: {key}")
            if isinstance(value, str) and "\n" in value:
                out.append(f"{pad}{key}: |")
                out.append(_block_text(value, indent + 2))
            elif isinstance(value, (dict, list)) and value:
                out.append(f"{pad}{key}:")
                out.append(dump(value, indent + 2))
            elif isinstance(value, (dict, list)):
                out.append(f"{pad}{key}:")  # 空は null と同じ扱いになる
            else:
                out.append(f"{pad}{key}: {scalar_text(value)}")
    elif isinstance(data, list):
        for item in data:
            if isinstance(item, (dict, list)) and item:
                body = dump(item, indent + 2)
                out.append(pad + "- " + body[indent + 2:])
            else:
                out.append(f"{pad}- {scalar_text(item)}")
    else:
        out.append(pad + scalar_text(data))
    return "\n".join(out)


def _block_text(text, indent):
    pad = " " * indent
    return "\n".join(pad + line if line else "" for line in text.rstrip("\n").split("\n"))
