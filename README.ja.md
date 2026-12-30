# T3 Build

**Claude 3D Build の T3 Code 版 — オープンソース・マルチモデル対応ハードウェアスタジオ（`Claude` · `GPT / Codex` · `Gemini`）**

*[T3 Code](https://t3.codes) 向けに設計 — **Codex・Claude Code・Gemini CLI** 単体でもそのまま動きます。*

[English](README.md) · [日本語](README.ja.md)

> **AI で生み出せるものは、もうコードだけじゃない。**
> 日用品・掃除道具・おもちゃ・動く機構から、電子基板＆実コンパイル C/Rust ファームウェアが 3D で動く本格ガジェットまで — [T3 Code](https://t3.codes) で好きな AI と話しながら何でも「バイブビルド」できます。

<p align="center">
  <img src="docs/media/t3-build-preview-ja.gif" alt="T3 Build — バイブビルド ライブプレビュー" width="100%" />
</p>

- **デモ動画（音声・スマホ向け大型字幕付き）**: [日本語 (`t3-build-demo.mp4`)](https://raw.githubusercontent.com/notef-neighbor/t3-build/main/docs/media/t3-build-demo.mp4) · [English (`t3-build-demo-en.mp4`)](https://raw.githubusercontent.com/notef-neighbor/t3-build/main/docs/media/t3-build-demo-en.mp4)

### ショーケース

| バイブビルド（日用品・掃除道具・おもちゃ・ガジェット） | 本格エンジニアリング（CAD・Pure-Rust PCB・Sculta・MuJoCo・ngspice・FEA・HIL） |
| --- | --- |
| ![バイブビルド ショーケース](docs/media/t3-build-vibe-showcase.png) | ![エンジニアリング ショーケース](docs/media/t3-build-pro-showcase.png) |

| 実コンパイル Rust ファームウェア HIL（`rustc` + `ngspice 47`） | 3D 四面体 FEA 強度解析（`gmsh` + `scikit-fem`） |
| --- | --- |
| ![3D WebGL 2 液晶で動作する Rust ファームウェア](docs/media/t3-build-rust-hil-3d.png) | ![3D 四面体 FEA 応力ヒートマップ](docs/media/t3-build-fea-3d.png) |

---

## 日本語クイックスタート（たった 3 ステップ）

1. **1 コマンドでインストール（macOS Apple Silicon / Linux）**
   ```bash
   curl -fsSL https://raw.githubusercontent.com/notef-neighbor/t3-build/main/install.sh | bash
   ```
   **Windows（PowerShell・実験的対応）:**
   ```powershell
   irm https://raw.githubusercontent.com/notef-neighbor/t3-build/main/install.ps1 | iex
   ```
   （※初回は独立 Python 3.12 エンジン導入のため 1〜3 分・約 1.5 GB 必要です）

2. **環境チェック**
   ```bash
   t3build doctor
   ```
   - **日用品・3D 小物づくり**: `coreReady: true`（CadQuery / FEA / MuJoCo 4.2）なら即スタートできます。
   - **電子工作フルセット**: `ngspice` / Pure-Rust `t3-pcb`（要 Rust）/ Sculta / `clang`・`rustc` も入っていれば全機能 `ok: true` です。

3. **T3 Code（または Codex / Claude Code / Gemini CLI 単体）で好きな AI に普通に話しかけるだけ！**
   > 「デスク用の角度調整できるスマホ＆ペンスタンドを作って 3D Studio で見せて」
   > 「タッチ液晶とロータリーダイヤル付きのポケットガジェットを設計して、JLCPCB 発注用基板と Rust ファームウェアまで動かして」

3D プリンターが無い場合でも、書き出した `.3mf` / `.stl` / `.step` を JLCPCB 3D Print や DMM.make などの造形サービスにそのまま入稿できます。

### 同梱サンプル（`examples/`）

- **日用品バイブビルド**:
  - [`examples/desk-phone-stand-design.py`](examples/desk-phone-stand-design.py) — 背もたれ角度ストッパー・抜け止めカラー・寸法スライダー 3 種付きスマホ＆ペンスタンド
  - [`examples/mini-desk-dustpan-design.py`](examples/mini-desk-dustpan-design.py) — TPU 35 枚フィンブラシ＆5 mm ソケット付き卓上ミニちりとり
- **本格メカ・ガジェット**:
  - [`examples/boxer-engine/design.py`](examples/boxer-engine/design.py) — 21 部品カットアウェイ水平対向ボクサーエンジン（PETG スナップ式コンロッド・ピストンピン・クランク FEA）
  - [`examples/smart-pocket-gadget-design.py`](examples/smart-pocket-gadget-design.py) — タッチ液晶＆ロータリーダイヤル付きポケットガジェット筐体

---

## 主な機能

- **マルチモデル＆マルチ環境対応**: **T3 Code** 上で **Claude / GPT・Codex / Gemini** どのモデルからでも利用でき、**Codex・Claude Code・Gemini CLI** 単体でもそのまま動作
- **パラメトリック B-Rep CAD（`Editor`）**: CadQuery + OpenCASCADE 厳密ソリッド、分解表示、2 点計測、**Pin-to-Edit**（`Change`）、`Following Agent` ライブ追従
- **500 Hz 物理シミュレーション（`Try it`）**: **MuJoCo 4.2** による歯車・スライド・カム・クランク連動＆落下・傾斜・3D ハンド掴み操作
- **3D 四面体 FEA 強度解析**: **gmsh + scikit-fem** によるフォン・ミーゼス応力ヒートマップ、ピーク基準安全率、MPa カラー凡例、`Find weak point`
- **1 プロンプト Pure-Rust PCB（`PCB`）**: Node.js 不要のネイティブ Rust 配線エンジン `t3-pcb`（電源短絡＆LCSC 品番整合ガード付き）で **JLCPCB 発注 ZIP**・**KiCad プロジェクト**・SVG・自動筐体を一括生成＋**EasyEDA Pro** ライブ連携
- **SPICE 回路連成（`Circuit`）**: **ngspice 47** によるモータードライバ＆電力保存 PCB 電源ツリー過渡解析（単独再実行可能な `circuit.cir`）
- **実コンパイル C / Rust ファームウェア HIL（`Firmware`）**: `clang` / `rustc` でネイティブコンパイルし、3D WebGL 2 液晶＋物理 3D ボタン＋`ngspice` 連動 3.3V 電圧降下再起動をライブ動作
- **3D プリンタ稼働プレビュー＆組立手順（`Build it`）**: 0% → 100% 造形プレビュー、印刷性警告（空中開始・重心外・薄壁）、ステップ別 3D 組立、1 クリック 3MF / STEP / STL(ZIP) / GLB / BOM / 手順書書き出し
- **Sculta 4 面スタジオ描画＆図面＆20 形式変換（`Sculta`）**: 4 面 PNG・ミリ寸法 SVG 図面・USDZ / BLEND / OBJ 等 20 形式変換
- **デスクトップ Studio ＋ スマホ（390px）インライン HTML**: チャット内でネットワーク不要の軽量 3D プレビュー

独立したオープンソースコミュニティプロジェクト（Apache-2.0）であり、Anthropic 社・T3 Tools 社とは無関係です。詳細な CLI リファレンス・MCP 設定・クレジットは [English README](README.md) をご覧ください。
