#!/usr/bin/env bash
# Build the QP solver (HPIPM and its BLASFEO library) into dependencies/install.
# First download them: see dependencies.repos.
#
#   ./build_hpipm.sh
#   BLASFEO_TARGET=ARMV8A_ARM_CORTEX_A57 HPIPM_TARGET=GENERIC ./build_hpipm.sh   # ARM computer
set -euo pipefail

cd "$(dirname "${BASH_SOURCE[0]}")/dependencies"
PREFIX="$PWD/install"
OPTIONS=(-DCMAKE_BUILD_TYPE=Release -DBUILD_SHARED_LIBS=OFF -DCMAKE_POSITION_INDEPENDENT_CODE=ON
         -DCMAKE_INSTALL_PREFIX="$PREFIX")

cmake -S blasfeo -B blasfeo/build "${OPTIONS[@]}" -DTARGET="${BLASFEO_TARGET:-X64_INTEL_HASWELL}" \
    -DCMAKE_ASM_FLAGS=-fPIC -DBLASFEO_EXAMPLES=OFF -DBLASFEO_TESTING=OFF
cmake --build blasfeo/build -j "$(nproc)"
cmake --install blasfeo/build

cmake -S hpipm -B hpipm/build "${OPTIONS[@]}" -DTARGET="${HPIPM_TARGET:-AVX}" \
    -DHPIPM_TESTING=OFF -DBLASFEO_PATH="$PREFIX"
cmake --build hpipm/build -j "$(nproc)"
cmake --install hpipm/build
