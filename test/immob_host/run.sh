#!/usr/bin/env bash
# Host test of the immobilizer state machine (src/services/immob/immob_engine.cpp, web
# portal docs/DIAGNOSTICS.md §2): not fitted, on -> pending -> on only after 10 s
# stationary (GNSS / OBD speed, engine idle), moving keeps pending, off immediate,
# persistence + reboot restore (released level first), save failures, factory reset.
#
#   test/immob_host/run.sh
#
# Needs only a host C++17 compiler. Nothing is downloaded.
set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
ROOT="$(cd "$HERE/../.." && pwd)"
BUILD="$HERE/build"
CXX="${CXX:-c++}"
mkdir -p "$BUILD"
"$CXX" -std=c++17 -O1 -g -Wall -Wextra -Wno-unused-parameter -fsanitize=address,undefined \
  -I"$ROOT/src" "$ROOT/src/services/immob/immob_engine.cpp" "$HERE/test_immob.cpp" -o "$BUILD/test_immob"
"$BUILD/test_immob"

# Settings whose name does not fit NVS (15 characters) need a short stored name: the relay
# polarity was silently lost at every reboot before 1.5.3.
python3 - "$ROOT/src/core/config.cpp" <<'PY'
import re, sys

src = open(sys.argv[1]).read()
keys = re.findall(r"^\s*(?:S|SS|I)\s*\((\w+),", src, re.M)
short = dict(re.findall(r'strcmp\(key, "(\w+)"\)\) return "(\w+)"', src))
stored = [short.get(k, k) for k in keys]
assert len(keys) > 50, "settings table not found"
bad = [k for k in stored if len(k) > 15]
assert not bad, f"names too long for NVS: {bad}"
assert len(set(stored)) == len(stored), "two settings share a stored name"
raw = re.findall(r"nv\.(?:isKey|get\w+|put\w+|remove)\(it\.key", src)
assert not raw, "use nvKey(it.key) for NVS access"
print(f"settings: {len(keys)} names fit NVS")
PY
