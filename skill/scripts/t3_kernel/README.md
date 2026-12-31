# t3_kernel — 3D の計算（Rust）

作成日: 2027-01-01
目的: スタジオの重い 3D 計算を 1 つの Rust にまとめる。同じソースから、ページ用の `assets/studio/t3_kernel.wasm` と、Python が `ctypes` で呼ぶライブラリができる。外部クレートは使わない。

## 中身

| ファイル | 役目 |
| --- | --- |
| `src/space.rs` | モデルの周りの空き（動きの全部を含む）と、カメラから見える点 |
| `src/grip.rs` | 何を持つか: つまみ・縁・指した点・握る胴 |
| `src/plan.rs` | 手の入り方。モデルにも机にも入らない道を選ぶ |
| `src/rig.rs` | 17 本の骨と 4 つの持ち方（pinch・wrap・press・palm）。指は 1 本ずつ触れるまで閉じる |
| `src/hand.rs` | 手のメッシュ（`hand_mesh.json`）と衝突用の球、GPU 用の細分割 |
| `src/bvh.rs`・`scene.rs` | 部品、光線での選択、表面への吸い付き |
| `src/sim.rs` | 机の上の自由落下と、記録したコマの間の姿勢 |
| `src/fea.rs` | どの向きの力でも応力・たわみ・色・断面・一番弱い向き |
| `src/mem.rs`・`native.rs` | WASM 側のメモリと、手元の PC 用の数学 |

## 使い方

```bash
bash build.sh            # assets/studio/t3_kernel.wasm を作る（輸出と輸入も確かめる）
bash build.sh --check    # 置いてある wasm がこのソースと同じか
bash build.sh --native   # Python 用ライブラリを作り、その場所を出す
bash build.sh --test     # cargo test
```

ビルドの途中の物は `~/.cache/open3dbuilds/t3-kernel` に入る。必要なのは Rust（`wasm32-unknown-unknown`）と Binaryen の `wasm-opt`。

ページ側の入口は `assets/studio/kernel.js`（`T3Kernel`）。ブラウザと Python を通したテストは `scripts/tests/test_kernel_wasm.py`。

## 約束

- 配列はポインタで渡し、数字は `io()` の 256 個の枠で渡す。渡した配列は、カーネルが使う間は呼んだ側が持ち続ける。
- 使うスレッドは 1 つだけ。
- pinch の計画は、前の JS と同じ答えを出す。変える時は、持ち方が変わることを承知の上で変える。
