#!/usr/bin/env bash
# Builds prog.hex (rv32i image) and expected.txt (host reference output).
set -euo pipefail
cd "$(dirname "$0")"
T=$(mktemp -d)
clang --target=riscv32 -march=rv32i -mabi=ilp32 -O2 -ffreestanding -fno-builtin -nostdlib \
  -mno-relax -fno-pic -fno-asynchronous-unwind-tables -fno-unwind-tables -c prog.c -o "$T/prog.o"
python3 -I elf2hex.py "$T/prog.o" prog.hex
gcc -DHOST -O1 -o "$T/host" prog.c && "$T/host" > expected.txt || true   # main returns 0x600D
rm -rf "$T"
