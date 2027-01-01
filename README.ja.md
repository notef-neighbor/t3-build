# T3 Build

**Claude 3D Build の T3 Code 版 — オープンソース・マルチモデル対応ハードウェアスタジオ（`Claude` · `GPT / Codex` · `Gemini`）**

*[T3 Code](https://t3.codes) 向けに設計 — **Codex・Claude Code・Gemini CLI** 単体でもそのまま動きます。*

[English](README.md) · [日本語](README.ja.md) · [更新履歴 (Changelog)](CHANGELOG.md)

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

## 日本語クイックスタート（URL を貼るだけ、または 1 コマンド導入）

- **一番かんたん（リポジトリ URL を貼るだけ！）**: **T3 Code / Claude Code / Codex** のチャットに `https://github.com/notef-neighbor/t3-build` を貼って「これで〇〇を作って」と話しかけるだけで、同梱の [`AGENTS.md`](AGENTS.md) / [`CLAUDE.md`](CLAUDE.md) に従って未導入なら自動インストールし、最初の 1 分以内にチャット内へ動く 3D プレビューを表示します。

1. **1 コマンドでインストール（macOS Apple Silicon / Linux）**
   ```bash
   curl -fsSL https://raw.githubusercontent.com/notef-neighbor/t3-build/main/install.sh | bash
   ```
   **Windows（PowerShell・実験的対応）:**
   ```powershell
   irm https://raw.githubusercontent.com/notef-neighbor/t3-build/main/install.ps1 | iex
   ```
   （※初回は独立 Python 3.12 エンジン導入のため 1〜3 分・約 1.5 GB 必要です）

   **既存ユーザーのアップデート（1 コマンド）:**
   ```bash
   t3build update skill
   ```
   *(Studio 上部バーと `t3build doctor` が新バージョンを自動通知します。`v0.1.x` からの初回更新のみ、上の `install.sh` / `install.ps1` 1 行コマンドを一度再実行してください。)*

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

## CLI で基板とファームウェアを試す

必要なエンジンを導入してから、空の作業フォルダで順に実行します。基板を生成し、その KiCad ファイルから別のプロジェクトに筐体を作って、電源回路をシミュレーションします。

```bash
t3build pcb generate ./my-controller --template pwm_motor_controller
t3build easyeda import ./my-pcb-case --file ./my-controller/pcb_mfg/kicad/t3_pwm_motor_controller.kicad_pcb --enclosure
t3build circuit from-pcb ./my-pcb-case --supply-v 5.0
t3build pcb generate ./custom --spec-file ./my-controller/pcb_mfg/board_spec.json
```

次は仮想ガジェットでボタンを押し、画面を PNG に保存します。初回の `flash` では C のサンプルを使います。Rust を試す場合は `--lang rust` を指定します。ファームウェアは手元の PC で実行されるため、信頼できるコードだけを使ってください。

```bash
t3build pcb generate ./pocket --template smart_pocket_gadget
t3build firmware status ./pocket
t3build firmware flash ./pocket --lang c
t3build firmware step ./pocket --btn btn_a --ticks 3 --dt-ms 16.5 --png ./screen.png
```

## 主な機能

- **マルチモデル＆マルチ環境対応**: **T3 Code** 上で **Claude / GPT・Codex / Gemini** どのモデルからでも利用でき、**Codex・Claude Code・Gemini CLI** 単体でもそのまま動作
- **パラメトリック B-Rep CAD（`Editor`）**: CadQuery + OpenCASCADE 厳密ソリッド、分解表示、2 点計測、**Pin-to-Edit**（`Change`）、`Following Agent` ライブ追従
- **500 Hz 物理シミュレーション＆汎用ロボティクス（`Try it`）**: **MuJoCo 4.2** による歯車・スライド・4 節閉リンク・凹形状 SDF 衝突＆**6 語 API（`base`/`joint`/`fix`/`couple`/`pose`/`sensor`）で組める多関節ロボット・ヒューマノイド**（`t3build robot export` で単一正本 **`robot.xml` (MJCF) / `robot.urdf` / `contract.json`** を自動パリティ検証付き出力、`t3build video` で物理・歩行・機構シミュレーションの **MP4 動画書き出し**、Studio 階層関節ツリー＆左右対称ペア表示、`Hold / Limp / Manual` 姿勢保持、**Pure-Rust WASM+Native 3D 核（`t3_kernel.wasm`）**＋**4 握りリアル 3D ハンド**）
- **0.13 ms 触れる 3D 四面体 FEA 強度解析**: **gmsh + scikit-fem + `t3_kernel.wasm`** による 3 軸厳密 2 次形式応力解析 — 3D 荷重矢印の大きさ＆向きを **0.13 ms**（オフライン HTML でも！）で厳密リアルタイム更新、**最弱方向の自動検出**、ライブ荷重位置移動（`30〜120 ms`）、断面カット表示、固定面破線枠＆誠実な変形開始荷重目安（未知材料は `notEvaluated`）
- **半自動プライバシー保護 Issue 報告（`t3build report`）**: ローカルパスや秘密情報を自動マスクした GitHub Issue ドラフトを作成し、ユーザーの明示承認後のみ `--submit` で投稿（MCP 全 40 ツール対応）
- **1 プロンプト Pure-Rust PCB（`PCB` / `t3-pcb` v0.2.2）**: Node.js 不要のネイティブ Rust 配線エンジン（**SOIC / TSSOP / QFN・LGA / QFP / DIP・Pico 40ピン / SOT-223 / 任意 `custom` パッド**・**0.125〜0.5 mm 自動ファインピッチグリッド**・**0.15 mm〜大電流 1.0–2.0 mm+ 可変配線幅**・**標準記号＋直交実配線の可読 KiCad/SVG 回路図**・広範電源短絡＆LCSC 実品番台帳ガード付き）で **JLCPCB 発注 ZIP**・**KiCad プロジェクト**・SVG・自動筐体を一括生成（PCA9685＋BMI270 搭載の `imu_servo_controller` テンプレ同梱）＋**EasyEDA Pro** ライブ連携
- **SPICE 回路連成（`Circuit`）**: **ngspice 47** によるモータードライバ＆電力保存 PCB 電源ツリー過渡解析（単独再実行可能な `circuit.cir`）
- **実コンパイル C / Rust ファームウェア HIL（`Firmware`）**: `clang` / `rustc` でネイティブコンパイルし、3D WebGL 2 液晶＋物理 3D ボタン＋`ngspice` 連動 3.3V 電圧降下再起動をライブ動作
- **3D プリンタ稼働プレビュー＆組立手順（`Build it`）**: 0% → 100% 造形プレビュー、印刷性警告（空中開始・重心外・薄壁）、ステップ別 3D 組立、1 クリック 3MF / STEP / STL(ZIP) / GLB / BOM / 手順書書き出し
- **実写パストレーシング・スタジオ描画（`t3build render`）**: 単一 `materials.py` 光学表から **8001 クリアレジン屈折／透過吸収・TPU 95A マット・アルミ 6061** を 1 コマンド描画（約 1.5 MB・依存ゼロの **[Bob](https://github.com/Bndrwe/bob)** Metal/CPU パストレーサーまたは **Blender Cycles**、未導入時は Sculta 自動フォールバック）
- **Sculta 4 面スタジオ描画＆図面＆20 形式変換（`Sculta`）**: 4 面 PNG・ミリ寸法 SVG 図面・USDZ / BLEND / OBJ 等 20 形式変換
- **デスクトップ Studio ＋ スマホ（390px）インライン HTML**: チャット内でネットワーク不要の軽量 3D プレビュー

独立したオープンソースコミュニティプロジェクト（Apache-2.0）であり、Anthropic 社・T3 Tools 社とは無関係です。詳細な CLI リファレンス・MCP 設定・クレジットは [English README](README.md) をご覧ください。
