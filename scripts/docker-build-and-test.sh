#!/usr/bin/env bash
# Builds the portable library and runs all tests inside the slim container.
# Usage: scripts/docker-build-and-test.sh [build-directory]
set -euo pipefail
root="$(cd "$(dirname "$0")/.." && pwd)"
build="${1:-$root/build-docker}"
mkdir -p "$build"
docker build --platform linux/amd64 -t carla-loc-dev "$root/docker"
docker run --rm --platform linux/amd64 -e JOBS="${JOBS:-1}" -v "$root:/work:ro" -v "$build:/build" carla-loc-dev bash -c '
  set -e
  cmake -S /work -B /build -DCMAKE_BUILD_TYPE=Release -DPCL_DIR="$PCL_DIR" -DLOC_REPLAY_HARNESS=ON -DLOC_REQUIRE_TESTS=ON
  cmake --build /build -- -j"${JOBS:-1}"
  cd /build && ctest --output-on-failure'
