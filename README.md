# BFBS

An LLM-grown suite of real, portable Verilog/SystemVerilog RTL benchmarks for FPGA CAD research. Pick a target count and let an agent (`agy`, `codex`, or `claude`) iteratively add designs, guided by Vendi-score diversity, verified in simulation, and synthesized through a generic Yosys 6-LUT flow (no place & route).

See [BENCHMARKS.md](BENCHMARKS.md) (or [benchmarks.csv](benchmarks.csv)) for the current suite, netlist stats, and diversity metrics.

## Requirements

- `iverilog` / `vvp`, Python 3
- Yosys with `yosys-slang` for `.sv` designs (`$YOSYS` or `$VTR_ROOT`, default `~/Dev/vtr-verilog-to-routing/build/bin/yosys`)
- One of `agy`, `codex`, or `claude` to generate new benchmarks

## Grow the suite

```bash
scripts/start.sh 100                  # auto-detect agy, codex, or claude
scripts/start.sh agy 100              # or pick explicitly: agy | codex | claude
scripts/start.sh codex 100 -- -m ...  # pass extra flags to the agent CLI
```

Or run interactively inside the repo: `/grow-benches N` in `agy` / `claude`, or `$grow-benches` in `codex`. Work is resumable — existing `benchmarks/*/meta.json` files count toward `N`.

## Manual scripts

```bash
scripts/sim.sh <name>                 # run testbench with Icarus Verilog
scripts/synth.sh <name>               # generic Yosys 6-LUT synthesis + stats
python3 scripts/make_table.py         # regenerate BENCHMARKS.md and benchmarks.csv
python3 scripts/diversity.py          # report Vendi diversity score
```

## Layout

```
benchmarks/<name>/     RTL (<name>.v|.sv), tb_<name>.v|.sv, meta.json, results.json
scripts/               sim, synth, table generation, diversity scoring, start.sh
AGENTS.md              Workflow and design rules (CLAUDE.md symlinks here)
.agents/skills/        grow-benches skill (agy, codex)
.claude/commands/      /grow-benches command (claude)
```
