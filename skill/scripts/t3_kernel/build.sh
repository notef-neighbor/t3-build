#!/bin/bash
# Builds the 3D kernel. No network, no crates, nothing but rustup's own targets.
#   build.sh            assets/studio/t3_kernel.wasm (needs the wasm32-unknown-unknown target and wasm-opt of Binaryen)
#   build.sh --check    builds it somewhere else and fails if the file in assets/studio is not the same
#   build.sh --native   library for this computer, for Python through ctypes. Prints its path
#   build.sh --test     cargo test
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")"
HERE=$PWD
[ -d "$HOME/.cargo/bin" ] && PATH="$HOME/.cargo/bin:$PATH"
export CARGO_TARGET_DIR="${CARGO_TARGET_DIR:-${XDG_CACHE_HOME:-$HOME/.cache}/open3dbuilds/t3-kernel}"
MODE=${1:-}
OUT="$HERE/../../assets/studio/t3_kernel.wasm"
MAX_BYTES=262144 # a page carries the kernel inside, so growth has to be a decision

case "$MODE" in
  --test) exec cargo test --quiet ;;
  --native)
    cargo build --quiet --release
    for ext in dylib so; do
      lib="$CARGO_TARGET_DIR/release/libt3_kernel.$ext"
      if [ -f "$lib" ]; then echo "$lib"; exit 0; fi
    done
    echo "No native library in $CARGO_TARGET_DIR/release" >&2; exit 1 ;;
  ""|--check) ;;
  *) sed -n '2,6p' "$0" >&2; exit 2 ;;
esac

[ "$MODE" = "--check" ] && OUT="$CARGO_TARGET_DIR/check.wasm"
RAW="$CARGO_TARGET_DIR/wasm32-unknown-unknown/release/t3_kernel.wasm"
RUSTFLAGS="-C target-feature=+simd128 -C link-arg=-zstack-size=131072 --remap-path-prefix=$HERE=." \
  cargo build --quiet --release --target wasm32-unknown-unknown
# Features by name. --all-features makes Binaryen 134 write compact imports (kind 0x7e), which no browser reads.
wasm-opt -O3 --enable-simd --enable-bulk-memory --enable-bulk-memory-opt --enable-sign-ext --enable-nontrapping-float-to-int \
  --enable-mutable-globals --enable-multivalue --enable-reference-types --strip-debug --strip-producers "$RAW" -o "$OUT"

bytes=$(wc -c < "$OUT" | tr -d ' ')
[ "$bytes" -le "$MAX_BYTES" ] || { echo "$bytes bytes are more than $MAX_BYTES" >&2; exit 1; }
if command -v node >/dev/null; then
  node -e '
    const m = new WebAssembly.Module(require("fs").readFileSync(process.argv[1]));
    const has = new Set(WebAssembly.Module.exports(m).map(e => e.name)), need = process.argv[2].split(" "), miss = need.filter(n => !has.has(n));
    const odd = WebAssembly.Module.imports(m).filter(i => i.module !== "m" || i.kind !== "function" || typeof Math[i.name] !== "function");
    if (miss.length || odd.length) { console.error("missing exports:", miss, "unknown imports:", odd); process.exit(1); }
  ' "$OUT" "$(grep -hA1 'no_mangle' src/*.rs | sed -n 's/.*extern "C" fn \([a-z0-9_]*\).*/\1/p' | sort -u | tr '\n' ' ' | sed 's/ $//') memory"
fi
if [ "$MODE" = "--check" ]; then
  cmp "$OUT" "$HERE/../../assets/studio/t3_kernel.wasm" && echo "t3_kernel.wasm is up to date"
else
  echo "$bytes bytes, base64 of gzip $(gzip -9nc "$OUT" | base64 | tr -d '\n' | wc -c | tr -d ' ') bytes: assets/studio/t3_kernel.wasm"
fi
