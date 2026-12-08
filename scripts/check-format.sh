#!/usr/bin/env bash
# Verifies (or with --fix applies) formatting. helper.{h,cpp} are unmodified
# starter files and are left as supplied.
set -euo pipefail
cd "$(dirname "$0")/.."
formatter="${CLANG_FORMAT:-clang-format-10}"
mapfile -t files < <(find include src tools tests -name '*.cpp' -o -name '*.h' |
  grep -v -e '^src/helper\.' | sort)
if [[ "${1:-}" == "--fix" ]]; then
  "$formatter" -i "${files[@]}"
else
  status=0
  for file in "${files[@]}"; do
    "$formatter" "$file" | diff -u "$file" - || status=1
  done
  exit $status
fi
