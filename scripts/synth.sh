#!/usr/bin/env bash
# Usage: scripts/synth.sh <name>
# Quick generic Yosys synthesis of benchmarks/<name>/<name>.{v,sv} (no place & route):
#   coarse synth (flatten, wreduce, alumacc, memory -nomap), then everything except adders
#   ($alu), multipliers ($mul) and memories ($mem_v2) is mapped to 6-LUTs + plain DFFs with
#   `abc -lut 6`. scripts/netlist_stats.py turns the netlist into results.json.
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
VTR_ROOT="${VTR_ROOT:-$HOME/Dev/vtr-verilog-to-routing}"
YOSYS="${YOSYS:-$VTR_ROOT/build/bin/yosys}"     # this build ships the yosys-slang plugin
name="$1"
dir="$ROOT/benchmarks/$name"
if   [[ -f "$dir/$name.sv" ]]; then read_cmd="plugin -i slang; read_slang $dir/$name.sv --top $name --unroll-limit 1000000"
elif [[ -f "$dir/$name.v"  ]]; then read_cmd="read_verilog $dir/$name.v"
else echo "no $dir/$name.{v,sv}" >&2; exit 1; fi
out="$ROOT/runs/$name/yosys"
mkdir -p "$out"
start=$(date +%s)
set +e
"$YOSYS" -q -l "$out/yosys.log" -p "
  $read_cmd
  hierarchy -check -top $name
  proc; flatten; opt_expr; opt_clean; opt -nodffe -nosdff; fsm; opt
  wreduce; peepopt; opt_clean
  alumacc t:\$mul %n
  opt; memory -nomap; opt_clean
  techmap t:\$mem_v2 t:\$mul t:\$alu t:\$macc %u %u %u %n
  opt -fast
  dffunmap
  abc -lut 6
  opt_clean
  stat
  write_json $out/$name.json
" > /dev/null 2>&1
rc=$?
set -e
end=$(date +%s)
[[ $rc -ne 0 ]] && tail -5 "$out/yosys.log"
python3 "$ROOT/scripts/netlist_stats.py" "$name" "$out/$name.json" $((end-start)) $rc
gzip -f "$out/$name.json" 2>/dev/null || true
exit $rc
