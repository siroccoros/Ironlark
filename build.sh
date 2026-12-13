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
pids=()

run_bg() {
  "$@" &
  pids+=($!)
}

# 1. Native bag recorder/replayer/verifier
run_bg "$CXX" "${COMMON[@]}" "${HIDDEN[@]}" -pthread "${LINK[@]}" \
  "$ROOT/tools/ilbag.cpp" -o "$ROOT/tools/ilbag" -lzstd -lrt -pthread

# 2. Pure C++20 autonomy executable (zero Python, zero NumPy, zero ctypes)
run_bg "$CXX" "${COMMON[@]}" "${HIDDEN[@]}" -pthread "${LINK[@]}" \
  -I"$ROOT/autonomy" -I"$ROOT/sensing" -I"$ROOT/controllers" \
  "$ROOT/autonomy/autonomy_main.cpp" -o "$ROOT/autonomy/ironlark-autonomy" -lm -lrt -pthread

# 3. Zero-fork in-process Webots plugins + standalone controller fallbacks
WB_INC=(-I"$WEBOTS_HOME/include/controller/c" -I"$ROOT/sensing")
WB_LIB=(-L"$WEBOTS_HOME/lib/controller" -lController -lm)
PLUGIN_LINK=(-Wl,--version-script="$ROOT/controllers/wbplugin.ver")

run_bg "$CXX" "${COMMON[@]}" "${HIDDEN[@]}" -fPIC -shared -pthread -DIRONLARK_INPROC_PLUGIN "${LINK[@]}" "${PLUGIN_LINK[@]}" "${WB_INC[@]}" \
  "$ROOT/controllers/flight_bridge/flight_bridge.cpp" \
  -o "$ROOT/controllers/flight_bridge/flight_bridge.wbplugin.so" -lm -lpthread -lrt -ldl

run_bg "$CXX" "${COMMON[@]}" "${HIDDEN[@]}" -pthread "${LINK[@]}" "${WB_INC[@]}" \
  "$ROOT/controllers/flight_bridge/flight_bridge.cpp" \
  -o "$ROOT/controllers/flight_bridge/flight_bridge" "${WB_LIB[@]}" -lpthread -lrt

run_bg "$CXX" "${COMMON[@]}" "${HIDDEN[@]}" -fPIC -shared -DIRONLARK_INPROC_PLUGIN "${LINK[@]}" "${PLUGIN_LINK[@]}" "${WB_INC[@]}" \
  "$ROOT/controllers/flight_observer/flight_observer.cpp" \
  -o "$ROOT/controllers/flight_observer/flight_observer.wbplugin.so" -lm

run_bg "$CXX" "${COMMON[@]}" "${HIDDEN[@]}" "${LINK[@]}" "${WB_INC[@]}" \
  "$ROOT/controllers/flight_observer/flight_observer.cpp" \
  -o "$ROOT/controllers/flight_observer/flight_observer" "${WB_LIB[@]}"

# 4. C++20 zero-regression gate binary (if present)
if [ -f "$ROOT/tools/gate.cpp" ]; then
  run_bg "$CXX" "${COMMON[@]}" "${HIDDEN[@]}" -pthread "${LINK[@]}" \
    -I"$ROOT/autonomy" -I"$ROOT/sensing" -I"$ROOT/controllers" \
    "$ROOT/tools/gate.cpp" -o "$ROOT/tools/ironlark-gate" -lm -lrt -pthread -ldl
fi

fail=0
for pid in "${pids[@]}"; do
  wait "$pid" || fail=1
done
if [ "$fail" -ne 0 ]; then
  echo "build.sh: FAILED" >&2
  exit 1
fi

t1=$(date +%s%N)
ms=$(( (t1 - t0) / 1000000 ))
echo "build.sh: built ${#pids[@]} targets in ${ms} ms ($CXX)"
