#!/usr/bin/env bash
# Generate all BFBS tangible RTL demo outputs (BMPs, WAVs, CSVs, labeled PNGs,
# animated GIFs, and plots) under demos/.
#
# Usage:
#   ./demos/run_demos.sh                  # run all 18 demos + make_gallery.py
#   ./demos/run_demos.sh median5x5 ...    # run selected demos + make_gallery.py
#   ./demos/run_demos.sh --list           # list available demo names
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT_DIR="$(cd "$SCRIPT_DIR/.." && pwd)"
DEMOS_DIR="$ROOT_DIR/demos"
TMP_DIR="$(mktemp -d "${TMPDIR:-/tmp}/bfbs_demos.XXXXXX")"
trap 'rm -rf "$TMP_DIR"' EXIT

JOBS="${JOBS:-8}"

ALL_DEMOS=(
    richardson_lucy_deconv
    av1_cdef_wiener
    ambisonic_hoa_dec
    mesh_skinning_gpu
    gpu_camera_orbit
    nbody_grav
    median5x5
    census_stereo
    mandelbrot
    cgh_hologram
    simt_gpu
    cfd_euler_weno5
    fhp_lattice_gas
    qstate_sim
    hh_neurons
    sudoku_solver
    chess_movegen
    snn_aer
)

usage() {
    cat <<EOF
Usage: $0 [--list] [demo ...]

Available demos:
  ${ALL_DEMOS[*]}

Environment:
  JOBS=<N>   Parallel worker count for multi-frame GPU renders (default: 8)
EOF
}

run_one() {
    local name="$1"
    echo "=== Running demo: $name ==="
    case "$name" in
        richardson_lucy_deconv)
            mkdir -p "$DEMOS_DIR/richardson_lucy_deconv"
            iverilog -g2005 -o "$TMP_DIR/demo_rl.vvp" \
                "$ROOT_DIR/benchmarks/richardson_lucy_deconv/tb_demo_deconv.v" \
                "$ROOT_DIR/benchmarks/richardson_lucy_deconv/richardson_lucy_deconv.v"
            (cd "$DEMOS_DIR/richardson_lucy_deconv" && vvp -n "$TMP_DIR/demo_rl.vvp")
            ;;
        av1_cdef_wiener)
            mkdir -p "$DEMOS_DIR/av1_cdef_wiener"
            iverilog -g2005 -o "$TMP_DIR/demo_av1.vvp" \
                "$ROOT_DIR/benchmarks/av1_cdef_wiener/tb_demo_cdef_wiener.v" \
                "$ROOT_DIR/benchmarks/av1_cdef_wiener/av1_cdef_wiener.v"
            (cd "$DEMOS_DIR/av1_cdef_wiener" && vvp -n "$TMP_DIR/demo_av1.vvp")
            ;;
        ambisonic_hoa_dec)
            mkdir -p "$DEMOS_DIR/ambisonic_hoa_dec"
            iverilog -g2005 -o "$TMP_DIR/demo_hoa.vvp" \
                "$ROOT_DIR/benchmarks/ambisonic_hoa_dec/tb_demo_orbit_wav.v" \
                "$ROOT_DIR/benchmarks/ambisonic_hoa_dec/ambisonic_hoa_dec.v"
            (cd "$DEMOS_DIR/ambisonic_hoa_dec" && vvp -n "$TMP_DIR/demo_hoa.vvp" +N_SAMPLES=36000)
            ;;
        mesh_skinning_gpu)
            mkdir -p "$DEMOS_DIR/mesh_skinning_gpu"
            iverilog -g2005 -o "$TMP_DIR/demo_skin_gpu.vvp" \
                "$ROOT_DIR/benchmarks/mesh_skinning/tb_demo_skinned_gpu.v" \
                "$ROOT_DIR/benchmarks/mesh_skinning/mesh_skinning.v" \
                "$ROOT_DIR/benchmarks/gpu_tile_raster_pipe/gpu_tile_raster_pipe.v"
            (cd "$DEMOS_DIR/mesh_skinning_gpu" && seq 0 15 | xargs -P "$JOBS" -I{} vvp -n "$TMP_DIR/demo_skin_gpu.vvp" +FRAME={} +N_FRAMES=16)
            ;;
        gpu_camera_orbit)
            mkdir -p "$DEMOS_DIR/gpu_camera_orbit"
            iverilog -g2005 -o "$TMP_DIR/demo_gpu_orbit.vvp" \
                "$ROOT_DIR/benchmarks/gpu_tile_raster_pipe/tb_demo_camera_orbit.v" \
                "$ROOT_DIR/benchmarks/gpu_tile_raster_pipe/gpu_tile_raster_pipe.v"
            (cd "$DEMOS_DIR/gpu_camera_orbit" && seq 0 15 | xargs -P "$JOBS" -I{} vvp -n "$TMP_DIR/demo_gpu_orbit.vvp" +FRAME={} +N_FRAMES=16)
            ;;
        nbody_grav)
            mkdir -p "$DEMOS_DIR/nbody_grav"
            iverilog -g2005 -I "$ROOT_DIR/benchmarks/nbody_grav" -o "$TMP_DIR/demo_nbody.vvp" \
                "$ROOT_DIR/benchmarks/nbody_grav/tb_demo_galaxy.v" \
                "$ROOT_DIR/benchmarks/nbody_grav/nbody_grav.v"
            (cd "$DEMOS_DIR/nbody_grav" && vvp -n "$TMP_DIR/demo_nbody.vvp")
            ;;
        median5x5)
            mkdir -p "$DEMOS_DIR/median5x5"
            iverilog -g2012 -o "$TMP_DIR/demo_median.vvp" \
                "$ROOT_DIR/benchmarks/median5x5/tb_demo_median.sv" \
                "$ROOT_DIR/benchmarks/median5x5/median5x5.sv"
            (cd "$DEMOS_DIR/median5x5" && vvp -n "$TMP_DIR/demo_median.vvp")
            ;;
        census_stereo)
            mkdir -p "$DEMOS_DIR/census_stereo"
            iverilog -g2012 -o "$TMP_DIR/demo_stereo.vvp" \
                "$ROOT_DIR/benchmarks/census_stereo/tb_demo_stereo.sv" \
                "$ROOT_DIR/benchmarks/census_stereo/census_stereo.sv"
            (cd "$DEMOS_DIR/census_stereo" && vvp -n "$TMP_DIR/demo_stereo.vvp")
            ;;
        mandelbrot)
            mkdir -p "$DEMOS_DIR/mandelbrot"
            iverilog -g2012 -o "$TMP_DIR/demo_mandel.vvp" \
                "$ROOT_DIR/benchmarks/mandelbrot/tb_demo_mandelbrot.sv" \
                "$ROOT_DIR/benchmarks/mandelbrot/mandelbrot.sv"
            (cd "$DEMOS_DIR/mandelbrot" && seq 0 15 | xargs -P "$JOBS" -I{} vvp -n "$TMP_DIR/demo_mandel.vvp" +FRAME={} +N_FRAMES=16)
            ;;
        cgh_hologram)
            mkdir -p "$DEMOS_DIR/cgh_hologram"
            iverilog -g2012 -o "$TMP_DIR/demo_cgh.vvp" \
                "$ROOT_DIR/benchmarks/cgh_hologram/tb_demo_hologram.sv" \
                "$ROOT_DIR/benchmarks/cgh_hologram/cgh_hologram.sv"
            (cd "$DEMOS_DIR/cgh_hologram" && vvp -n "$TMP_DIR/demo_cgh.vvp")
            ;;
        simt_gpu)
            mkdir -p "$DEMOS_DIR/simt_gpu"
            iverilog -g2012 -I "$ROOT_DIR/benchmarks/simt_gpu" -o "$TMP_DIR/demo_simt.vvp" \
                "$ROOT_DIR/benchmarks/simt_gpu/tb_demo_shader.sv" \
                "$ROOT_DIR/benchmarks/simt_gpu/simt_gpu.sv"
            (cd "$DEMOS_DIR/simt_gpu" && seq 0 7 | xargs -P "$JOBS" -I{} vvp -n "$TMP_DIR/demo_simt.vvp" +FRAME={} +N_FRAMES=8)
            ;;
        cfd_euler_weno5)
            mkdir -p "$DEMOS_DIR/cfd_euler_weno5"
            iverilog -g2005 -o "$TMP_DIR/demo_cfd.vvp" \
                "$ROOT_DIR/benchmarks/cfd_euler_weno5/tb_demo_cfd.v" \
                "$ROOT_DIR/benchmarks/cfd_euler_weno5/cfd_euler_weno5.v"
            (cd "$DEMOS_DIR/cfd_euler_weno5" && vvp -n "$TMP_DIR/demo_cfd.vvp")
            ;;
        fhp_lattice_gas)
            mkdir -p "$DEMOS_DIR/fhp_lattice_gas"
            iverilog -g2012 -o "$TMP_DIR/demo_fhp.vvp" \
                "$ROOT_DIR/benchmarks/fhp_lattice_gas/tb_demo_windtunnel.sv" \
                "$ROOT_DIR/benchmarks/fhp_lattice_gas/fhp_lattice_gas.sv"
            (cd "$DEMOS_DIR/fhp_lattice_gas" && \
                seq 0 15 | xargs -P "$JOBS" -I{} vvp -n "$TMP_DIR/demo_fhp.vvp" +FRAME={} +N_FRAMES=16 && \
                { echo "frame,step,r,c,obs,p_mask"; for i in $(seq -w 0 15); do tail -n +2 "fhp_frame_${i}.csv"; done; } > fhp_frames.csv && \
                rm -f fhp_frame_*.csv)
            ;;
        qstate_sim)
            mkdir -p "$DEMOS_DIR/qstate_sim"
            iverilog -g2012 -o "$TMP_DIR/demo_grover.vvp" \
                "$ROOT_DIR/benchmarks/qstate_sim/qstate_sim.sv" \
                "$ROOT_DIR/benchmarks/qstate_sim/tb_demo_grover.sv"
            (cd "$DEMOS_DIR/qstate_sim" && vvp -n "$TMP_DIR/demo_grover.vvp")
            ;;
        hh_neurons)
            mkdir -p "$DEMOS_DIR/hh_neurons"
            # Minimal Icarus 13.0 enum-ternary cast shim on a temp copy (benchmark RTL untouched)
            sed "s/st <= steps == 32'd1 ? S_IDLE : S_BEGIN;/st <= state_t'(steps == 32'd1 ? S_IDLE : S_BEGIN);/" \
                "$ROOT_DIR/benchmarks/hh_neurons/hh_neurons.sv" > "$TMP_DIR/hh_neurons_iv13.sv"
            iverilog -g2012 -o "$TMP_DIR/demo_hh.vvp" \
                "$ROOT_DIR/benchmarks/hh_neurons/tb_demo_brainwave.sv" \
                "$TMP_DIR/hh_neurons_iv13.sv"
            (cd "$DEMOS_DIR/hh_neurons" && vvp -n "$TMP_DIR/demo_hh.vvp")
            ;;
        sudoku_solver)
            mkdir -p "$DEMOS_DIR/sudoku_solver"
            iverilog -g2005 -o "$TMP_DIR/demo_sudoku.vvp" \
                "$ROOT_DIR/benchmarks/sudoku_solver/tb_demo_sudoku.v" \
                "$ROOT_DIR/benchmarks/sudoku_solver/sudoku_solver.v"
            (cd "$DEMOS_DIR/sudoku_solver" && vvp -n "$TMP_DIR/demo_sudoku.vvp")
            ;;
        chess_movegen)
            mkdir -p "$DEMOS_DIR/chess_movegen"
            # Minimal Icarus 13.0 enum-ternary cast shim on a temp copy (benchmark RTL untouched)
            sed -E \
                -e "s/st <= (\(!SPLIT && dep == 4'd1\) \? LEAF : SEL);/st <= state_t'(\1);/" \
                -e "s/st <= (\(sp == 4'd0\) \? DONE : POP1);/st <= state_t'(\1);/" \
                -e "s/st <= (\(stale & rest\) \? AN1 : SEL);/st <= state_t'(\1);/" \
                "$ROOT_DIR/benchmarks/chess_movegen/chess_movegen.sv" > "$TMP_DIR/chess_movegen_iv13.sv"
            iverilog -g2012 -o "$TMP_DIR/demo_chess.vvp" \
                "$ROOT_DIR/benchmarks/chess_movegen/tb_demo_chess.sv" \
                "$TMP_DIR/chess_movegen_iv13.sv"
            (cd "$DEMOS_DIR/chess_movegen" && vvp -n "$TMP_DIR/demo_chess.vvp")
            ;;
        snn_aer)
            mkdir -p "$DEMOS_DIR/snn_aer"
            iverilog -g2005 -o "$TMP_DIR/demo_snn.vvp" \
                "$ROOT_DIR/benchmarks/snn_aer/tb_demo_snn_edge.v" \
                "$ROOT_DIR/benchmarks/snn_aer/snn_aer.v"
            (cd "$DEMOS_DIR/snn_aer" && vvp -n "$TMP_DIR/demo_snn.vvp")
            ;;
        *)
            echo "Unknown demo: $name" >&2
            usage >&2
            exit 1
            ;;
    esac
}

if [[ "${1:-}" == "-h" || "${1:-}" == "--help" ]]; then
    usage
    exit 0
fi
if [[ "${1:-}" == "--list" ]]; then
    printf '%s\n' "${ALL_DEMOS[@]}"
    exit 0
fi

TARGETS=("$@")
if [[ ${#TARGETS[@]} -eq 0 ]]; then
    TARGETS=("${ALL_DEMOS[@]}")
fi

for demo in "${TARGETS[@]}"; do
    run_one "$demo"
done

echo "=== Building gallery assets ==="
python3 "$DEMOS_DIR/make_gallery.py"
echo "Done. Outputs written under demos/."
