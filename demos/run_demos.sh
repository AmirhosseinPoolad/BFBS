#!/usr/bin/env bash
# Generate all BFBS tangible RTL demo outputs (BMPs, WAVs, CSVs, labeled PNGs,
# animated GIFs, and plots) under demos/.
#
# Usage:
#   ./demos/run_demos.sh                  # run all 8 demos + make_gallery.py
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
