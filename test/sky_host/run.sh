#!/usr/bin/env bash
# Host test of the GSV sky-view parser (src/services/gnss_sky.h), ASan/UBSan.
set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
ROOT="$(cd "$HERE/../.." && pwd)"
mkdir -p "$HERE/build"
"${CXX:-c++}" -std=c++17 -O1 -g -Wall -Wextra -fsanitize=address,undefined \
  -I"$ROOT/src" "$HERE/test_sky.cpp" -o "$HERE/build/test_sky"
"$HERE/build/test_sky"
