#!/usr/bin/env bash
# Usage: scripts/sim.sh <name> : runs benchmarks/<name>/tb_<name>.{v,sv} with Icarus.
# The testbench must print "PASS" on success (and "FAIL ..." otherwise). It runs with
# cwd = benchmarks/<name>/, so it may $readmemh files relative to that directory.
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"; name="$1"; d="$ROOT/benchmarks/$name"
pick() { for f in "$@"; do [[ -f "$f" ]] && { echo "$f"; return; }; done; echo "missing: $*" >&2; exit 1; }
src=$(pick "$d/$name.sv" "$d/$name.v")
tb=$(pick "$d/tb_$name.sv" "$d/tb_$name.v")
out="$ROOT/runs/$name.sim"; mkdir -p "$ROOT/runs"
iverilog -g2012 -o "$out.vvp" -I "$d" "$tb" "$src"
(cd "$d" && timeout ${SIM_TIMEOUT:-600} vvp -n "$out.vvp") | tee "$out.log" | tail -5
grep -q '^PASS' "$out.log"
