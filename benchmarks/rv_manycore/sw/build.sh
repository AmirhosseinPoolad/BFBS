#!/usr/bin/env bash
# Builds prog.hex (rv32im image) and expected_RxC.txt for the TB torus sizes.
set -euo pipefail
cd "$(dirname "$0")"
T=$(mktemp -d)
clang --target=riscv32 -march=rv32im -mabi=ilp32 -O2 -ffreestanding -fno-builtin -nostdlib \
  -mno-relax -fno-pic -fno-asynchronous-unwind-tables -fno-unwind-tables -c prog.c -o "$T/prog.o"
python3 -I elf2hex.py "$T/prog.o" prog.hex
gcc -DHOST -O1 -o "$T/host" prog.c
for d in "4 4" "3 5"; do set -- $d; "$T/host" $1 $2 > expected_${1}x${2}.txt; done
rm -rf "$T"
