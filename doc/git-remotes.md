# Git リモート

このワークスペースとドキュメントは **別リポジトリ** です。`origin` を取り違えると fetch / push が失敗するか、別プロジェクトへ送ってしまいます。

| リモート名 | リポジトリ | 用途 |
|---|---|---|
| `origin` | [KAIT-WHALES/whale-done](https://github.com/KAIT-WHALES/whale-done) | このアプリ本体。`git pull` / `git push` / PR はここ |
| `domain-doc` | [KAIT-WHALES/domain-doc](https://github.com/KAIT-WHALES/domain-doc) | `doc/domain-doc/` の subtree 専用 |

```bash
git remote -v
```

期待する例:

```
origin      git@github.com:KAIT-WHALES/whale-done.git
domain-doc  git@github.com:KAIT-WHALES/domain-doc.git
```

HTTPS でも構いません。ホスト名が `gh-personal` など SSH config の別名でも、**パスが `KAIT-WHALES/whale-done` であること**が条件です。

## よくある間違い

- **`origin` が `KAIT-WHALES/domain-doc` になっている**  
  本体の `git fetch origin` がドキュメント倉庫に向かい、権限や内容が噛み合いません。
- **URL が `domain-doc/.git` のように余分な `/` を含む**  
  GitHub が別リポジトリと解釈し、`Repository not found` になります。正しくは `domain-doc.git` です。

直し方:

```bash
git remote set-url origin git@github.com:KAIT-WHALES/whale-done.git
git remote set-url domain-doc git@github.com:KAIT-WHALES/domain-doc.git
git fetch origin
```

`doc/domain-doc/` 自体の編集ルールと subtree の push 手順は [AGENTS.md](../AGENTS.md) を見てください。
