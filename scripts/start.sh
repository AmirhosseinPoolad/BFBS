#!/usr/bin/env bash
# Usage: scripts/start.sh [N]  : run the benchmark-generation loop headless until N benchmarks exist.
# Interactive alternative: open `claude` in this directory and type `/grow-benches N`.
set -euo pipefail
cd "$(dirname "$0")/.."
N="${1:-50}"
exec claude -p "/grow-benches $N" --permission-mode acceptEdits \
  --allowedTools "Bash(scripts/*)" "Bash(python3 scripts/*)" "Bash(iverilog *)" "Bash(vvp *)" "Bash(mkdir *)" Read Write Edit
