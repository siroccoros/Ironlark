#!/usr/bin/env bash
# Single-command Handmade parallel build for all Ironlark native binaries & plugins.
set -euo pipefail

ROOT="$(CDPATH='' cd -- "$(dirname -- "$0")" && pwd)"
if [ -z "${WEBOTS_HOME:-}" ]; then
  if [ -d "$ROOT/../ironlark-webots/include/controller/c" ]; then
    WEBOTS_HOME="$(readlink -f "$ROOT/../ironlark-webots")"
  elif [ -d "$ROOT/.cache/ironlark-webots/include/controller/c" ]; then
    WEBOTS_HOME="$(readlink -f "$ROOT/.cache/ironlark-webots")"
  elif [ -d "$ROOT/webots/include/controller/c" ]; then
    WEBOTS_HOME="$(readlink -f "$ROOT/webots")"
  else
    echo "build.sh: set WEBOTS_HOME to https://github.com/siroccoros/ironlark-webots (or run ./ironlark setup)" >&2
    exit 1
  fi
fi

CXX="${CXX:-$(command -v clang++ || command -v g++)}"

if [ "${1:-}" = "--sanitizers" ]; then
  SAN_TMP="$(mktemp -d)"
  trap 'rm -rf "$SAN_TMP"' EXIT
  SAN_COMMON=(-std=c++20 -O1 -g -fno-omit-frame-pointer -Wall -Wextra -Werror -pthread -I"$ROOT/autonomy" -I"$ROOT/sensing" -I"$ROOT/controllers")
  if "$CXX" --version 2>&1 | grep -qi clang; then
    SAN_COMMON+=(-Wno-unknown-warning-option -Wno-invalid-feature-combination)
  fi
  echo "build.sh: compiling ASan+UBSan and TSan gate binaries ($CXX)..."
  "$CXX" "${SAN_COMMON[@]}" -fsanitize=address,undefined -fno-sanitize-recover=all \
    "$ROOT/tools/gate.cpp" "$ROOT/autonomy/math_kernels.cpp" \
    -o "$SAN_TMP/ironlark-gate-asan" -lm -lrt -pthread -ldl &
  p_asan=$!
  "$CXX" "${SAN_COMMON[@]}" -fsanitize=thread \
    "$ROOT/tools/gate.cpp" "$ROOT/autonomy/math_kernels.cpp" \
    -o "$SAN_TMP/ironlark-gate-tsan" -lm -lrt -pthread -ldl &
  p_tsan=$!
  wait "$p_asan"
  wait "$p_tsan"
  echo "=== Running ASan + UBSan gate suite ==="
  ASAN_OPTIONS=detect_leaks=1:abort_on_error=1:halt_on_error=1 \
    UBSAN_OPTIONS=print_stacktrace=1:halt_on_error=1 \
    "$SAN_TMP/ironlark-gate-asan" --unit-only --root "$ROOT"
  echo "=== Running TSan gate suite ==="
  TSAN_OPTIONS=halt_on_error=1:second_deadlock_stack=1 \
    "$SAN_TMP/ironlark-gate-tsan" --unit-only --root "$ROOT"
  exit 0
fi

COMMON=(-std=c++20 -O3 -DNDEBUG -march=native -ffunction-sections -fdata-sections -Wall -Wextra -Werror)
if "$CXX" --version 2>&1 | grep -qi clang; then
  COMMON+=(-Wno-unknown-warning-option -Wno-invalid-feature-combination)
fi
HIDDEN=(-fvisibility=hidden -fvisibility-inlines-hidden)
LINK=(-s -Wl,--gc-sections -Wl,--as-needed -Wl,-z,pack-relative-relocs)
if command -v ld.lld >/dev/null 2>&1 && "$CXX" --version 2>&1 | grep -qi clang; then
  LINK+=(-fuse-ld=lld -Wl,--icf=safe)
fi

t0=$(date +%s%N)
BUILD_TMP="$(mktemp -d)"
trap 'rm -rf "$BUILD_TMP"' EXIT
JOBS="$(nproc 2>/dev/null || echo 4)"
pids=()
active=0

run_bg() {
  while [ "$active" -ge "$JOBS" ]; do
    wait -n || fail=1
    active=$((active - 1))
  done
  "$@" &
  pids+=($!)
  active=$((active + 1))
}

fail=0
WB_INC=(-I"$WEBOTS_HOME/include/controller/c" -I"$ROOT/sensing")
WB_LIB=(-L"$WEBOTS_HOME/lib/controller" -lController -lm)
PLUGIN_LINK=(-Wl,--version-script="$ROOT/controllers/wbplugin.ver")

# Schedule longest compile units first (LPT) capped at nproc to avoid oversubscription thrash.
if [ -f "$ROOT/tools/gate.cpp" ]; then
  run_bg "$CXX" "${COMMON[@]}" "${HIDDEN[@]}" -pthread \
    -I"$ROOT/autonomy" -I"$ROOT/sensing" -I"$ROOT/controllers" \
    -c "$ROOT/tools/gate.cpp" -o "$BUILD_TMP/gate.o"
fi

run_bg "$CXX" "${COMMON[@]}" "${HIDDEN[@]}" -pthread \
  -I"$ROOT/autonomy" -I"$ROOT/sensing" -I"$ROOT/controllers" \
  -c "$ROOT/autonomy/autonomy_main.cpp" -o "$BUILD_TMP/autonomy_main.o"

run_bg "$CXX" "${COMMON[@]}" "${HIDDEN[@]}" -fPIC -shared -DIRONLARK_INPROC_PLUGIN "${LINK[@]}" "${PLUGIN_LINK[@]}" "${WB_INC[@]}" \
  "$ROOT/controllers/flight_observer/flight_observer.cpp" \
  -o "$ROOT/controllers/flight_observer/flight_observer.wbplugin.so" -lm

run_bg "$CXX" "${COMMON[@]}" "${HIDDEN[@]}" "${LINK[@]}" "${WB_INC[@]}" \
  "$ROOT/controllers/flight_observer/flight_observer.cpp" \
  -o "$ROOT/controllers/flight_observer/flight_observer" "${WB_LIB[@]}"

run_bg "$CXX" "${COMMON[@]}" "${HIDDEN[@]}" -fPIC -shared -pthread -DIRONLARK_INPROC_PLUGIN "${LINK[@]}" "${PLUGIN_LINK[@]}" "${WB_INC[@]}" \
  "$ROOT/controllers/flight_bridge/flight_bridge.cpp" \
  -o "$ROOT/controllers/flight_bridge/flight_bridge.wbplugin.so" -lm -lpthread -lrt -ldl

run_bg "$CXX" "${COMMON[@]}" "${HIDDEN[@]}" -pthread "${LINK[@]}" "${WB_INC[@]}" \
  "$ROOT/controllers/flight_bridge/flight_bridge.cpp" \
  -o "$ROOT/controllers/flight_bridge/flight_bridge" "${WB_LIB[@]}" -lpthread -lrt

run_bg "$CXX" "${COMMON[@]}" "${HIDDEN[@]}" -I"$ROOT/autonomy" \
  -c "$ROOT/autonomy/math_kernels.cpp" -o "$BUILD_TMP/math_kernels.o"

run_bg "$CXX" "${COMMON[@]}" "${HIDDEN[@]}" -pthread "${LINK[@]}" \
  "$ROOT/tools/ilbag.cpp" -o "$ROOT/tools/ilbag" -lzstd -lrt -pthread

for pid in "${pids[@]}"; do
  wait "$pid" || fail=1
done
if [ "$fail" -ne 0 ]; then
  echo "build.sh: FAILED" >&2
  exit 1
fi

# Parallel link for autonomy + gate using shared math_kernels.o
lpids=()
"$CXX" "${COMMON[@]}" "${HIDDEN[@]}" -pthread "${LINK[@]}" \
  "$BUILD_TMP/autonomy_main.o" "$BUILD_TMP/math_kernels.o" \
  -o "$ROOT/autonomy/ironlark-autonomy" -lm -lrt -pthread &
lpids+=($!)
if [ -f "$BUILD_TMP/gate.o" ]; then
  "$CXX" "${COMMON[@]}" "${HIDDEN[@]}" -pthread "${LINK[@]}" \
    "$BUILD_TMP/gate.o" "$BUILD_TMP/math_kernels.o" \
    -o "$ROOT/tools/ironlark-gate" -lm -lrt -pthread -ldl &
  lpids+=($!)
fi
for pid in "${lpids[@]}"; do
  wait "$pid" || fail=1
done
if [ "$fail" -ne 0 ]; then
  echo "build.sh: LINK FAILED" >&2
  exit 1
fi

t1=$(date +%s%N)
ms=$(( (t1 - t0) / 1000000 ))
echo "build.sh: built 7 targets in ${ms} ms ($CXX)"
