# AGENTS.md

このリポジトリを扱うすべてのAIモデル・エージェントは、以下のルールを必ず順守すること。

## domain-doc との関係

`doc/domain-doc/` は git subtree として管理されており、単独のリポジトリ
`https://github.com/KAIT-WHALES/domain-doc.git`（リモート名: `domain-doc`）と連携している。

### 基本方針

- **`doc/domain-doc/` 配下のドキュメントは、domain-docリポジトリ側が正（唯一の変更源）とする。**
- **このリポジトリ側から `doc/domain-doc/` 配下を変更してはならない。**
  - ドキュメントの新規作成・編集・削除のいずれも禁止。
  - 編集が必要な場合は、domain-docリポジトリ側で変更し、このリポジトリへ subtree pull で取り込むこと。

### やむを得ずこのリポジトリから変更する場合

1. 変更を行ったら**必ずその場で、すぐに** domain-doc リポジトリへ push すること。
   （変更したまま放置してはならない。）
2. push 手順（domain-doc リポジトリの `main` ブランチへ反映）:
   ```
   git subtree split --prefix=doc/domain-doc -b subtree-push-tmp HEAD
   git push domain-doc subtree-push-tmp:main
   git branch -D subtree-push-tmp
   ```
3. **domain-doc リポジトリと差分が重なった場合（競合・コンフリクト）は、必ず domain-doc 側の変更を優先すること。**
   - このリポジトリ側の変更を捨ててでも、domain-doc 側の内容を採用する。
   - domain-doc 側の変更が正であり、このリポジトリ側の変更はそれに従属するものとして扱う。