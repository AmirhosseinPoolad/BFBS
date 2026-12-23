# BFBS: workflow

Goal: grow a suite of **real** Verilog/SystemVerilog circuits for FPGA CAD research. Each one
implements a real function (a standard algorithm, protocol, or datapath) and is not a synthetic
netlist. Every benchmark is synthesized with a quick generic Yosys flow (`scripts/synth.sh`; no place
& route) and appears in `BENCHMARKS.md`. Keep adding benchmarks until there are **N** of them
(default 50). Start or resume the loop interactively with the `grow-benches` skill/command
(`/grow-benches N` in `agy`/`claude`, `$grow-benches` in `codex`), or headlessly with
`scripts/start.sh [agy|codex|claude] N`.

## Layout

```
benchmarks/<name>/<name>.v|.sv   design; top module is named <name>
benchmarks/<name>/tb_<name>.v|sv optional self-checking testbench (prints "PASS")
benchmarks/<name>/meta.json      hand-written metadata (see below)
benchmarks/<name>/results.json   written by scripts/netlist_stats.py
runs/<name>/yosys/               synth log + <name>.json.gz netlist
BENCHMARKS.md, benchmarks.csv    generated table (scripts/make_table.py)
README.md                        table between the markers is generated too
```

meta.json:
```json
{"index": 7, "name": "sha256_core", "domain": "Cryptography", "language": "Verilog",
 "description": "FIPS 180-4 SHA-256, one round per cycle", "verified": true,
 "notes": "test vectors: 'abc', 2-block NIST message"}
```

## The loop: one benchmark per stage

Work on **one benchmark at a time, strictly sequentially**: finish a stage (RTL, sim, synthesis,
table) before starting the next one.

1. `python3 scripts/diversity.py --suggest 3` reports the current Vendi score and the
   target profiles with the largest gain.
2. Choose a real design that hits one of those profiles. Estimate its atoms, depth and atom
   mix with the knobs below, and compare candidates with
   `scripts/diversity.py --candidate`. The prediction is only for choosing; once a design is
   chosen, it is committed.
3. Write the RTL in `benchmarks/<name>/`. Rules:
   - It must do something real and correct, so no random or proxy logic.
   - Write it as behavioral, portable RTL: infer `*` for DSPs and `reg [..] mem [..]` with
     synchronous reads for BRAM. Don't instantiate hard macros.
   - Keep I/O modest (well under ~400 pins). Wide data goes through a narrow streaming or
     load interface so the design isn't I/O-bound.
   - Parameterize when that's natural. Size it with parameter defaults, since the flow
     uses the defaults.
   - Use `.sv` for SystemVerilog, which is parsed by yosys-slang (`read_slang`), and
     `.v` for plain Verilog-2005, which uses the default yosys frontend. Either is fine.
   - Portability pitfalls:
     - A register array indexed by a variable, or written from two places, becomes a
       multi-write-port memory. Keep a separate working
       register, write the array with constant indices, and mark it `(* mem2reg *)`.
     - SystemVerilog unpacked register arrays (`logic [7:0] x [N]`) can be turned into
       small memories and crash partial mapping. Use packed arrays
       (`logic [N-1:0][7:0] x`) for registers. Keep unpacked arrays for real memories only.
     - Use localparams, not functions with `/` or `%`, for elaboration-time index math.
4. Write a self-checking testbench when a golden reference is practical (standard test
   vectors, or a behavioral model in the TB). Run `scripts/sim.sh <name>` and set
   `verified` to match.
5. Run `scripts/synth.sh <name>`: quick generic Yosys synthesis (flatten, coarse opt, alumacc,
   `memory -nomap`; everything except adders, multipliers and memories mapped by
   `abc -lut 6`), then `results.json` with atom counts, logic depth and fanout from the
   netlist. No place & route. It takes seconds to minutes.
6. If synthesis fails, fix the RTL and rerun. Do **not** resize,
   redesign or swap the design because the measured profile differs from the prediction or
   the measured Vendi gain is low: pre-implementation estimates aren't accurate enough to
   judge by. Keep the measured result and add it to the table.
7. Run `python3 scripts/make_table.py` to regenerate the table.

## Diversity: objective measure, no fixed quotas

Diversity is measured by the **Vendi score** (`scripts/diversity.py`): the effective number of
distinct benchmarks, i.e. the exponential of the entropy of the eigenvalues of the normalized
similarity matrix. It ranges from 1 (all identical) to N (all fully distinct).
**Relative diversity = Vendi / N** in (0, 1] is the number to keep high as N grows.

- Each benchmark is a vector on fixed scales: log size, log logic depth, LUT/FF/adder/RAM atom
  mix, log multiplier density (multipliers per atom), log fanout and domain. Each group spans a
  distance of about 1.
  The kernel is a weighted **mixture** of per-group kernels: **size 6, depth 1, mix 1, mult 1,
  fanout 1, domain 0.5** (domain is 1 within a domain, 0 across). Size uses an RBF of width one decade
  (sigma 0.1), the others sigma 0.35. Designs of the same size stay >= 57% similar however else
  they differ, so the score automatically rewards spreading sizes most.
- **Size spread is the priority.** Keep sizes spread across all decades (1k .. 10M atoms); the
  suite skews small, so favor filling the empty large decades (1M .. 10M) over adding more
  small designs.
- `make_table.py` prints the overall score and a per-axis relative Vendi. A low axis value
  means the suite is collapsed along that axis.
- **Selection rule**: choose the next benchmark to maximize the Vendi gain.
  - `scripts/diversity.py --suggest 3` gives the target feature profiles with the largest gain.
  - Before writing RTL, estimate the planned design's profile and check it with
    `scripts/diversity.py --candidate '<json>'`. Pick the real design with the best
    predicted gain. A negative gain means it is a near-duplicate.
  - The prediction guides selection only. After implementation, the measured numbers go into
    the table as they are; they are not a reason to rework the design.
- Domain counts through the kernel (weight 0.5), so repeating a domain is allowed but costs some gain.
- Size labels in the table (Small <100k, Medium 100k-1M, Large >1M atoms) are descriptive only.

## Knobs (atom counting in scripts/netlist_stats.py)

- Each `*` that survives as a Yosys `$mul` cell is one multiplier atom.
- Inferred memories (`$mem_v2`) count one RAM slice per data bit per 2048-deep chunk.
- Adder chains: each `$alu` output bit (`+`, `-`, comparisons) is one adder atom.
- Everything else becomes 6-LUTs and plain DFFs (enables/resets folded into LUTs).
- Reaching >1M atoms: replicate real compute units (PE arrays, multi-core, many lanes or
  channels). Every FF, LUT and adder bit is one atom, so wide pipelines scale quickly.

## Commands

```
scripts/sim.sh <name>          # iverilog sim of tb_<name>
scripts/synth.sh <name>        # quick Yosys generic synthesis, then results.json
python3 scripts/make_table.py  # regenerate BENCHMARKS.md / benchmarks.csv / README table
```
Yosys is the slang-enabled build at `$VTR_ROOT/build/bin/yosys` (`$VTR_ROOT` default
`~/Dev/vtr-verilog-to-routing`; override with `$YOSYS`).
