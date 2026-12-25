#!/usr/bin/env bash
# Usage: scripts/start.sh [--agent agy|codex|claude] [N] [-- extra-cli-args...]
#        scripts/start.sh [agy|codex|claude] [N] [-- extra-cli-args...]
#
# Runs the benchmark-generation loop headless to add N new benchmarks (default 50).
# Agent selection order: --agent / positional agent > $AGENT > auto-detect (agy, codex, claude).
# Interactive alternatives:
#   agy / claude : run `/grow-benches N`
#   codex        : run `$grow-benches` to add N new benchmarks
set -euo pipefail
cd "$(dirname "$0")/.."

usage() {
  sed -n '2,9p' "$0" | sed 's/^# \{0,1\}//'
}

agent="${AGENT:-}"
N=""
extra_args=()

while [[ $# -gt 0 ]]; do
  case "$1" in
    -h|--help) usage; exit 0 ;;
    -a|--agent)
      [[ $# -ge 2 ]] || { echo "missing value for $1" >&2; exit 2; }
      agent="$2"; shift 2 ;;
    --agent=*)
      agent="${1#*=}"; shift ;;
    --)
      shift; extra_args=("$@"); break ;;
    agy|codex|claude)
      [[ -z "$agent" ]] || { echo "agent already set to $agent" >&2; exit 2; }
      agent="$1"; shift ;;
    [0-9]*)
      [[ -z "$N" ]] || { echo "unexpected argument: $1" >&2; exit 2; }
      N="$1"; shift ;;
    *)
      echo "unknown argument: $1" >&2; usage >&2; exit 2 ;;
  esac
done

N="${N:-50}"
[[ "$N" =~ ^[1-9][0-9]*$ ]] || { echo "invalid count: $N" >&2; exit 2; }

if [[ -z "$agent" ]]; then
  for candidate in agy codex claude; do
    if command -v "$candidate" >/dev/null 2>&1; then
      agent="$candidate"
      break
    fi
  done
  if [[ -z "$agent" ]]; then
    echo "no supported agent CLI found on PATH (need agy, codex, or claude)" >&2
    exit 1
  fi
fi

case "$agent" in
  agy|codex|claude) ;;
  *) echo "unsupported agent: $agent (expected agy, codex, or claude)" >&2; exit 2 ;;
esac

command -v "$agent" >/dev/null 2>&1 || { echo "$agent not found on PATH" >&2; exit 1; }

case "$agent" in
  agy)
    exec agy -p "/grow-benches $N" --dangerously-skip-permissions "${extra_args[@]}"
    ;;
  codex)
    exec codex exec --sandbox workspace-write "${extra_args[@]}" \
      "Follow the grow-benches skill (.agents/skills/grow-benches/SKILL.md) and AGENTS.md to add N=$N new benchmarks to the suite."
    ;;
  claude)
    exec claude -p "/grow-benches $N" --permission-mode acceptEdits \
      --allowedTools "Bash(scripts/*)" "Bash(python3 scripts/*)" "Bash(iverilog *)" "Bash(vvp *)" "Bash(mkdir *)" "Bash(git *)" "Bash(gh *)" Read Write Edit \
      "${extra_args[@]}"
    ;;
esac
