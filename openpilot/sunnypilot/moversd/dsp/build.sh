#!/usr/bin/env bash
# Build the block-matching kernel for the SDM845 compute DSP (Hexagon v65, HVX 128-byte) with stock clang + lld.
# Loaded at runtime through tinygrad's FastRPC loader; the DSP accepts it with this device's test signature.
set -e
cd "$(dirname "$0")"
clang --target=hexagon -mcpu=hexagonv65 -fuse-ld=lld -nostdlib -mhvx=v65 -mhvx-length=128b -shared -Tlink.ld \
  -O3 -fno-strict-aliasing -Wall -Werror -fno-stack-protector -fPIC -ffreestanding bm.c -o bm.so
