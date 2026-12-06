#!/usr/bin/env bash
# Host test of the watchdog stall decision (src/core/watch_logic.h), ASan/UBSan.
set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
ROOT="$(cd "$HERE/../.." && pwd)"
mkdir -p "$HERE/build"
"${CXX:-c++}" -std=c++17 -O1 -g -Wall -Wextra -fsanitize=address,undefined \
  -I"$ROOT/src" "$HERE/test_watch.cpp" -o "$HERE/build/test_watch"
"$HERE/build/test_watch"
