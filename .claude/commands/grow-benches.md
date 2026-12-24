---
description: Grow the benchmark suite to N benchmarks (default 50), guided by diversity
argument-hint: "[N]"
---
Target N = $ARGUMENTS (if empty, use N = 50).

Follow `AGENTS.md` strictly:
1. Run `python3 scripts/make_table.py` to check the current count and diversity. If already >= N, report that and stop.
2. Repeat the workflow in `AGENTS.md` until N benchmarks exist (`benchmarks/*/meta.json` files count toward N, so this is resumable), keeping memory and compute usage in mind.
3. When all N are done, summarize the final diversity report and point to `BENCHMARKS.md`.
