#!/usr/bin/env bash
set -euo pipefail

# Build Sunshine with VA-API and its gaze receiver. Additional arguments are
# passed to CMake, for example to select locally available dependencies.
root_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
build_dir="${root_dir}/cmake-build-gaze-local"

cmake -S "${root_dir}" -B "${build_dir}" -G Ninja \
  -DCMAKE_BUILD_TYPE=Release \
  -DBUILD_TESTS=OFF \
  -DSUNSHINE_ENABLE_VAAPI=ON \
  -DSUNSHINE_ENABLE_CUDA=OFF \
  -DSUNSHINE_ENABLE_VULKAN=OFF \
  -DSUNSHINE_ENABLE_TRAY=OFF \
  -DSUNSHINE_ASSETS_DIR_DEF="${build_dir}/assets" \
  "$@"
cmake --build "${build_dir}" --target sunshine web-ui --parallel "${CMAKE_BUILD_PARALLEL_LEVEL:-2}"

printf '\nBuilt %s/sunshine\n' "${build_dir}"
