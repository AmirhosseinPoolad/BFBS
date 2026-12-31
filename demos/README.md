# BFBS Tangible Output Demos

This directory contains scripts and documentation to generate rendered images, animated GIFs, playable WAV audio, and diagnostic plots by simulating existing RTL benchmarks from the BFBS suite under Icarus Verilog (`iverilog` + `vvp`). run [`./demos/run_demos.sh`](run_demos.sh) to reproduce them.

Each demo is driven by a **self-contained Verilog/SystemVerilog testbench** (`benchmarks/<name>/tb_demo_*.{v,sv}`) that synthesizes its own realistic test stimulus, configures and runs the unmodified RTL circuit, verifies key metrics (PSNR, L1 convergence, disparity accuracy, clipping), and writes native `.bmp` / `.wav` / `.csv` files directly from simulation. The companion script [`make_gallery.py`](make_gallery.py) adds labeled headers, builds animated GIFs, and renders the Ambisonic speaker-energy dashboard.

---

## 1. `richardson_lucy_deconv` — Iterative 2D Optical Deconvolution

- **RTL circuit:** [`benchmarks/richardson_lucy_deconv/richardson_lucy_deconv.v`](../benchmarks/richardson_lucy_deconv/richardson_lucy_deconv.v) — `64×64` unsigned 16-bit Q4.12 fixed-point Richardson-Lucy deconvolution accelerator with a 16-pixel/cycle forward `9×9` PSF convolution engine, 16-lane pipelined ratio divider, flipped `9×9` adjoint correlation engine, multiplicative positivity update, and L1 convergence monitor (`2,608` multipliers).
- **Demo testbench:** [`benchmarks/richardson_lucy_deconv/tb_demo_deconv.v`](../benchmarks/richardson_lucy_deconv/tb_demo_deconv.v)

### Exact Input
- **Ground-truth scene (`64×64` grayscale, Q4.12 where `0.0..1.0` maps to `0..4096`):** A synthetic Hubble-style astronomical and optical resolution target over a dark `0.03` space background containing:
  - A ringed planet (Saturn) tilted by `24°` with Lambertian limb shading, equatorial cloud bands, and a dark Cassini division gap in the ring.
  - A closely spaced binary star pair in the upper right (intentionally closer than the PSF width so blurring merges them into a single blob), plus a 4-point diffraction-spiked star and faint companion in the lower left.
  - A thin corner bracket and twin fiducial dots in the upper left.
  - High-contrast 3-bar vertical and 4-bar horizontal USAF-style resolution bars in the lower right.
- **Point Spread Function (`9×9` Q4.12 kernel, normalized to sum to exact `4096`):** An elliptical 2D Gaussian optical blur (`σ_u = 1.55`, `σ_v = 1.15`, rotated `25°`).
- **Observed hardware input:** The ground-truth scene convolved with the `9×9` PSF using replicate-edge boundary clamping (`PSNR = 15.86 dB`). Loaded pixel-by-pixel into the DUT's observation BRAM alongside the 81 PSF taps, `eps = 6` (`≈ 0.0015`), and `tol = 0`.

### What the Hardware Computes & Outputs
The testbench runs four independent hardware deconvolution passes (`max_iters = 1, 5, 15, 30`) and reads back the deconvolved `64×64` frame from the DUT's active ping-pong output BRAM after each pass:

| Stage | Hardware Cycles | Final L1 Delta | PSNR vs. Ground Truth |
|---|--:|--:|--:|
| Blurred observation input | — | — | `15.86 dB` |
| RTL Iter 1 | `590` | `154,580` | `16.17 dB` |
| RTL Iter 5 | `1,918` | `37,238` | `16.88 dB` |
| RTL Iter 15 | `5,238` | `14,626` | `17.88 dB` |
| RTL Iter 30 | `10,218` | `7,873` | `18.80 dB` |

- **Native `64×64` 24-bit BMPs:** [`rl_gt.bmp`](richardson_lucy_deconv/rl_gt.bmp), [`rl_blurred.bmp`](richardson_lucy_deconv/rl_blurred.bmp), [`rl_iter01.bmp`](richardson_lucy_deconv/rl_iter01.bmp), [`rl_iter05.bmp`](richardson_lucy_deconv/rl_iter05.bmp), [`rl_iter15.bmp`](richardson_lucy_deconv/rl_iter15.bmp), [`rl_iter30.bmp`](richardson_lucy_deconv/rl_iter30.bmp).
- **Comparison strip (`4×` nearest-neighbor upscaled):** [`rl_deconv_strip_labeled.png`](richardson_lucy_deconv/rl_deconv_strip_labeled.png) (and raw [`rl_deconv_strip.bmp`](richardson_lucy_deconv/rl_deconv_strip.bmp)) showing all six stages left-to-right: *Ground Truth | Blurred (9×9 PSF) | RL Iter 1 | RL Iter 5 | RL Iter 15 | RL Iter 30*. Watch Saturn's ring openings carve back out, the smeared vertical resolution bars separate cleanly into three bars, and the merged binary stars resolve into distinct points.
- **Animated progression GIF:** [`rl_deconv_iters.gif`](richardson_lucy_deconv/rl_deconv_iters.gif) stepping through *Blurred → Iter 1 → Iter 5 → Iter 15 → Iter 30 → Ground Truth*.

---

## 2. `av1_cdef_wiener` — AV1 In-Loop CDEF De-Ringing & 7×7 Wiener Restoration

- **RTL circuit:** [`benchmarks/av1_cdef_wiener/av1_cdef_wiener.v`](../benchmarks/av1_cdef_wiener/av1_cdef_wiener.v) — Full AV1 Section 7.15 + 7.17.4 10-bit luma loop-restoration pipeline up to `128×128` (`2×2` grid of `64×64` superblocks): 8-direction `8×8` block orientation detector, parallel 64-pixel non-linear CDEF directional filter, and 16-lane `7×7` separable symmetric Wiener filter.
- **Demo testbench:** [`benchmarks/av1_cdef_wiener/tb_demo_cdef_wiener.v`](../benchmarks/av1_cdef_wiener/tb_demo_cdef_wiener.v)

### Exact Input
- **Clean 10-bit luma scene (`128×128`, pixel range `0..1023`):** A four-quadrant architectural and geometric test chart designed so that strong edges occur at all eight AV1 CDEF orientations (`0°, 26.6°, 45°, 63.4°, 90°, -63.4°, -45°, -26.6°`):
  - *Top-left:* Concentric circular rings (sweeping continuously around `360°`).
  - *Top-right:* 16-spoke Siemens sunburst dial (radial spokes hitting every orientation bin).
  - *Bottom-left:* Classical temple pavilion with a pitched `±26.6°` roof pediment, horizontal `0°` entablature and steps, and four vertical `90°` columns.
  - *Bottom-right:* Nested `±45°` diamonds over diagonal background stripes.
- **Simulated codec degradation (hardware input):** Mild separable `[1, 6, 1]/8 × [1, 6, 1]/8` transform-quantization low-pass softening + strong high-frequency Gibbs ringing halos (`±58` luma near high-contrast edges, `±12` elsewhere) + `±8` `8×8` transform-block DC step + pseudo-Gaussian quantization noise (`PSNR = 25.73 dB`).
- **Hardware filter configuration:**
  - *Pass 1 (CDEF only):* Per-64×64-superblock CDEF table programmed via `cdef_sb_wr_en` (`cdef_use_sb_tbl = 1`, `cdef_pri_strength = 48`, `cdef_sec_strength = 16`), `cdef_damping = 6`, `wiener_bypass = 1`.
  - *Pass 2 (CDEF + Wiener):* Same per-superblock CDEF table plus a `7×7` symmetric sharpening/de-ringing Wiener kernel `[1, -3, -15, 162, -15, -3, 1] / 128` (`h0 = v0 = 1, h1 = v1 = -3, h2 = v2 = -15`, hardware computes center tap `128 - 2*(t0+t1+t2) = 162`) that inverts high-frequency attenuation while keeping CDEF's ringing suppression.

### What the Hardware Computes & Outputs
- **Pass 1 (CDEF only):** `10,758` clock cycles, raises PSNR from `25.73 dB → 26.09 dB` by suppressing edge ringing and quantization speckle without blurring across detected edge directions.
- **Pass 2 (CDEF + 7×7 Wiener):** `10,788` clock cycles, raises PSNR to `28.64 dB` (`+2.91 dB` over the degraded input) by sharpening the softened edges cleanly.
- **Per-block 8-direction readout (`dir_rd_dir` across all `16×16 = 256` `8×8` blocks):** Every orientation bin is exercised (`d0=56, d1=22, d2=26, d3=26, d4=45, d5=32, d6=25, d7=24`).
- **Individual `128×128` BMPs:** [`av1_clean.bmp`](av1_cdef_wiener/av1_clean.bmp), [`av1_noisy.bmp`](av1_cdef_wiener/av1_noisy.bmp), [`av1_cdef.bmp`](av1_cdef_wiener/av1_cdef.bmp), [`av1_cdef_wiener.bmp`](av1_cdef_wiener/av1_cdef_wiener.bmp), and [`av1_dir_map.bmp`](av1_cdef_wiener/av1_dir_map.bmp) (color-coded by the 8 detected AV1 directions with white orientation strokes drawn inside each `8×8` block over the RTL-restored luma).
- **Comparison strip (`2×` upscaled):** [`av1_comparison_strip_labeled.png`](av1_cdef_wiener/av1_comparison_strip_labeled.png) (and raw [`av1_comparison_strip.bmp`](av1_cdef_wiener/av1_comparison_strip.bmp)) showing all 5 panels side-by-side: *Clean 10-bit Luma | Ringing + Blur Input | RTL CDEF Only | RTL CDEF + 7×7 Wiener | RTL 8-Dir Edge Map*.

---

## 3. `ambisonic_hoa_dec` — 3D Higher-Order Ambisonics Spatial Audio Orbit

- **RTL circuit:** [`benchmarks/ambisonic_hoa_dec/ambisonic_hoa_dec.v`](../benchmarks/ambisonic_hoa_dec/ambisonic_hoa_dec.v) — 3rd-order (16-channel ACN/SN3D) Higher-Order Ambisonics dual-band 3D dome decoder to 12 speakers in 24-bit Q1.23 audio: 16-channel Linkwitz-Riley 2nd-order (LR2) crossover bank, dual-band Basic LF + max-$r_E$ HF `12×16` decoding matrix (`192` multipliers), per-speaker fractional delay lines & distance trim, and 12 parallel soft-knee peak limiters.
- **Demo testbench:** [`benchmarks/ambisonic_hoa_dec/tb_demo_orbit_wav.v`](../benchmarks/ambisonic_hoa_dec/tb_demo_orbit_wav.v)

### Exact Input
- **Loaded DSP configuration (all 4 RTL subsystems active, zero testbench audio DSP):**
  - Exact bilinear LR2 crossover coefficients at `fc = 700 Hz` for `fs = 24,000 Hz` (with inverted high-pass polarity so `H_LP(z) + H_HP(z)` is an exact flat all-pass).
  - **Preset 0 (12-speaker 3D dome):** Regular icosahedron coordinates (`S0..S4` at `+26.57°`, `S5..S9` at `-26.57°`, zenith `S10`, nadir `S11`) with non-uniform physical studio radii (`1.85–2.50 m`) aligned in RTL via per-speaker Q0.8 fractional time-of-flight delay lines (`cfg_sel = 3`, up to `45.48` samples) and Q2.16 inverse-distance trim multipliers (`cfg_sel = 6`, `0.85–1.15`). Dual-band Basic LF (`<700 Hz`) + exact 3rd-order max-$r_E$ HF (`>700 Hz`) decoding matrices.
  - **Preset 1 (direct RTL stereo virtual-mic pair):** Switches the RTL preset bank (`cfg_sel = 4, addr = 4`) so `S0` decodes a Left virtual mic (`+70°`) and `S1` decodes a Right virtual mic (`-70°`) with 1st-order cardioid LF (`<700 Hz`) and sharper 3rd-order directional HF (`>700 Hz`), symmetric `2.50`-sample RTL fractional delay, and `1.05` trim.
  - **RTL soft-knee peak limiter:** Threshold `0.45` (`-6.9 dBFS`) + 64-entry smooth C1 soft-knee gain LUT (`cfg_sel = 4/5`).
- **Synthesized 3D audio source (`36,000` frames = `1.50 s` @ `24 kHz`):** A bright Cmaj9 pentatonic plucked arpeggio (`C4, E4, G4, B4, D5, E5, G5, C5`, 16 notes with harmonics `1, 2, 3, 5, 7` so both LF and HF crossover bands are strongly excited) layered over a warm `196 Hz + 293.66 Hz` sustained pad, driven hot enough for the RTL limiter to engage smoothly on note attacks.
- **3D spatial trajectory:** As the arpeggio plays, the mono source is encoded on the fly into all 16 ACN/SN3D spherical harmonic channels (`576,000` Q1.23 samples per pass) while orbiting a full `360°` horizontally (`Front 0° → Left 90° → Back 180° → Right 270° → Front 360°`) and undulating vertically through two elevation cycles (`±31.5°`).

### What the Hardware Computes & Outputs
Both passes write raw `dut.out_sample` values directly to 16-bit PCM at exact unity (`1.0×`) gain with **zero testbench delay lines, zero testbench mixing, and zero testbench gain scaling**:

- **Raw 12-channel dome WAV (RTL Preset 0):** [`ambisonic_orbit_12ch.wav`](ambisonic_hoa_dec/ambisonic_orbit_12ch.wav) (`12 ch`, `16-bit PCM`, `24 kHz`, `1.50 s`; peak `0.6370`, RTL soft-knee limiter actively engaged on `4,129 / 36,000` frames).
- **Playable direct-RTL stereo WAV (RTL Preset 1):** [`ambisonic_orbit_stereo.wav`](ambisonic_hoa_dec/ambisonic_orbit_stereo.wav) (`2 ch`, `16-bit PCM`, `24 kHz`, `1.50 s`; raw `S0` Left & `S1` Right outputs straight from hardware, peak `0.6063`, RTL limiter active on `3,665 / 36,000` frames, `8.5×–13.1×` L/R RMS separation at `90°`/`270°`). On headphones, you hear the plucked notes sweep smoothly around your head (`Front → Left → softer/darker Back → Right → Front`) purely from the RTL's dual-band spherical-harmonic decoder.
- **Visual dashboard & telemetry:** [`ambisonic_orbit_viz.png`](ambisonic_hoa_dec/ambisonic_orbit_viz.png) (rendered from [`ambisonic_speaker_rms.csv`](ambisonic_hoa_dec/ambisonic_speaker_rms.csv) and the Preset 1 stereo WAV):
  - *Top panel:* 12-speaker RMS energy heatmap over time showing the spatialized acoustic beam handing off cleanly from `S0 (0°) → S1 (72°) → S6 (108°) → S7 (180°) → S3 (216°) → S4/S8 (252°–288°) → S9 (324°) → S0 (360°)`.
  - *Bottom panel:* Direct RTL Preset 1 Left (`S0`, cyan) vs. Right (`S1`, coral) output waveform.

---

## 4. `mesh_skinning` + `gpu_tile_raster_pipe` — End-to-End Hardware-Skinned 3D Animation (Static Camera)

- **RTL circuits (instantiated together in one testbench):**
  1. [`benchmarks/mesh_skinning/mesh_skinning.v`](../benchmarks/mesh_skinning/mesh_skinning.v) — 32-lane 4-bone Linear Blend Skinning (LBS) skeletal mesh deformation accelerator (`Q3.8` signed 12-bit vertex coordinates & `3×4` affine bone matrices, 8-bit bone weights with dynamic reciprocal normalization).
  2. [`benchmarks/gpu_tile_raster_pipe/gpu_tile_raster_pipe.v`](../benchmarks/gpu_tile_raster_pipe/gpu_tile_raster_pipe.v) — `64×64` tile-based 3D immediate-mode graphics rasterizer with vertex MVP transform, backface culling, Early-Z occlusion, `32×32` RGB888 texture mapping, 4 dynamic Blinn-Phong + Schlick-Fresnel lights, depth fog, and tone mapping.
- **Demo testbench:** [`benchmarks/mesh_skinning/tb_demo_skinned_gpu.v`](../benchmarks/mesh_skinning/tb_demo_skinned_gpu.v)

### Exact Input
- **Bind-pose rigged 3D mesh (`29` vertices loaded into `mesh_skinning` BRAMs across lanes `0..28`):**
  - A 4-segment tapered articulated robotic spire (5 stacked square rings of 4 vertices + a golden pyramid crown apex) plus two large articulated wing/arm fins (coral-orange right fin, cyan-teal left fin).
  - Each ring and wing vertex carries smooth 4-bone skin weights (`w0..w3` summing to `255`): the base ring is rigidly anchored to Bone 0, intermediate rings smoothly blend across adjacent bone pairs `(0,1)`, `(1,2)`, `(2,3)`, and the crown and wingtips are driven by Bones 2 and 3.
  - Mesh topology: `44` deformed mesh triangles (`32` textured spire quads + `4` golden crown tris + `8` double-sided wing-fin tris) plus `2` static textured checkerboard floor triangles (`46` triangles total).
- **Per-frame skeletal animation (`16` frames over a seamless cycle, static camera):**
  - Four hierarchical `3×4` bone matrices loaded into `mesh_skinning` each frame: Bone 0 stays anchored while Bones 1, 2, and 3 apply progressively larger phase-lagged lateral bends (`±0.24`, `±0.48`, `±0.68 rad`) and helical Y-axis twists (`±0.28`, `±0.55`, `±0.85 rad`).
  - A **completely static** perspective camera (`yaw = 0.22 rad ≈ 13°`, `pitch = 0.30 rad ≈ 17°`), 4 colored directional lights, deep twilight sky clear color, and a `32×32` procedural panel-line texture configured in `gpu_tile_raster_pipe`. Locking the camera ensures the floor stays completely stationary so 100% of the visible motion comes from `mesh_skinning`'s hardware skeletal deformation.

### What the Hardware Computes & Outputs
On every frame, `mesh_skinning` runs two hardware passes with **zero per-frame geometry or normal math in the testbench**:
1. **Pass 1 (`[R|t]`, `n_verts = 1`):** Deforms all `29` bind-pose vertex positions in parallel across 32 lanes.
2. **Pass 2 (`[R|0]`, `n_verts = 3`):** Zeroes bone translations while reusing the exact bone rotations `R` to skin all `44` static bind-pose triangle normals in hardware (preloaded once at asset setup in BRAM addresses `1..2`).

The raw signed 12-bit Q3.8 hardware outputs `(rd_x, rd_y, rd_z)` for both positions and normals are shifted directly to Q4.12 (`{q12, 4'b0000}`) and streamed into `gpu_tile_raster_pipe`, whose hardware `3×3` normal matrix and per-pixel Newton-Raphson `rsqrt` normalizer handle camera-space transformation and re-normalization (`12,454–12,893` GPU clock cycles/frame, culling `22–23` backfacing triangles, Early-Z rejecting `229–272` occluded pixels, and shading `1,865–1,934` visible pixels per frame).

- **Animated 3D GIF (`4×` upscaled to `256×256`, 16 frames looping):** [`skinned_mesh_gpu.gif`](mesh_skinning_gpu/skinned_mesh_gpu.gif) showing the hardware-deformed spire flexing, twisting, and flapping its coral and cyan wings on the stationary checkered stage.
- **Keyframe contact sheet (`2×4` grid):** [`skinned_mesh_strip.png`](mesh_skinning_gpu/skinned_mesh_strip.png) displaying 8 evenly spaced skeletal flex phases (`0°` through `315°`).
- **Native `64×64` frame BMPs:** [`skinned_frame_00.bmp`](mesh_skinning_gpu/skinned_frame_00.bmp) through [`skinned_frame_15.bmp`](mesh_skinning_gpu/skinned_frame_15.bmp).

---

## 5. `gpu_tile_raster_pipe` — Moving-Camera 3D Architectural Diorama (GPU Only)

- **RTL circuit:** [`benchmarks/gpu_tile_raster_pipe/gpu_tile_raster_pipe.v`](../benchmarks/gpu_tile_raster_pipe/gpu_tile_raster_pipe.v) — Standalone `64×64` tile-based 3D graphics pipeline (MVP vertex transform, backface culling, Early-Z occlusion, `32×32` RGB888 texture sampling, 4 dynamic Blinn-Phong + Schlick-Fresnel lights, depth fog, and tone mapping).
- **Demo testbench:** [`benchmarks/gpu_tile_raster_pipe/tb_demo_camera_orbit.v`](../benchmarks/gpu_tile_raster_pipe/tb_demo_camera_orbit.v)

### Exact Input
- **Static 3D diorama (`40` triangles, uploaded once to the GPU's vertex command BRAM):**
  - Textured square checkerboard floor plane at `y = -0.62` (`2` triangles).
  - Central textured 3D cube sitting on the stage (`10` triangles, open bottom) mapped with a `32×32` architectural tile texture.
  - Floating golden 8-sided octahedron crystal hovering directly above the cube (`8` triangles, specular-shaded).
  - Tall coral-orange architectural pillar at front-right (`10` triangles) and sleek cyan-teal obelisk at back-left (`10` triangles), positioned asymmetrically to produce dramatic parallax and front-to-back Early-Z occlusion as the camera swings around.
- **Moving camera trajectory (`16` frames over a full `360°` turntable orbit):**
  - Only the `4×4` perspective MVP matrix and `3×3` normal matrix change between frames (`cam_yaw = 2π·f/16 + 0.45`, gentle elevation wave `cam_pitch = 0.36 + 0.10·sin(phase)` spanning `15°–26°`). All triangle vertices remain completely stationary in hardware memory.

### What the Hardware Computes & Outputs
Each frame runs the full vertex transform, backface culling (`16–18` triangles culled per frame), tile binning, Early-Z rejection (spiking up to `145` occluded pixels whenever the coral pillar or cyan obelisk passes directly in front of the central cube), and 4-light fragment shading (`2,364–2,784` shaded pixels in `12,099–12,749` clock cycles/frame).

- **Animated 3D orbit GIF (`4×` upscaled to `256×256`, 16 frames looping):** [`gpu_camera_orbit.gif`](gpu_camera_orbit/gpu_camera_orbit.gif).
- **Keyframe contact sheet (`2×4` grid):** [`gpu_camera_orbit_strip.png`](gpu_camera_orbit/gpu_camera_orbit_strip.png) showing `0°` through `315°` camera yaw.
- **Native `64×64` frame BMPs:** [`orbit_frame_00.bmp`](gpu_camera_orbit/orbit_frame_00.bmp) through [`orbit_frame_15.bmp`](gpu_camera_orbit/orbit_frame_15.bmp).

---

## 6. `nbody_grav` — GRAPE Hardware Gravity Accelerator: Colliding Spiral Galaxies

- **RTL circuit:** [`benchmarks/nbody_grav/nbody_grav.v`](../benchmarks/nbody_grav/nbody_grav.v) — GRAPE-style direct-summation 3D Newtonian gravity accelerator with parallel force pipelines (`NI = 16` pipelines instantiated here), mixed 32-bit fixed-point positions / 24-bit mantissa floating-point `r²` & `1024`-entry piecewise-linear `(r² + ε²)^(-3/2)` ROM interpolation, and 64-bit fixed-point force accumulators.
- **Demo testbench:** [`benchmarks/nbody_grav/tb_demo_galaxy.v`](../benchmarks/nbody_grav/tb_demo_galaxy.v)

### Exact Input
- **Initial astrophysical conditions (`64` gravitating 3D bodies = `2` colliding tilted disk galaxies):**
  - *Galaxy A (cyan/blue):* `1` massive galactic core (`m = 3.20`) starting at `(-1.65, +0.75, +0.18)` with velocity `(+0.58, -0.34, -0.05)` surrounded by `31` orbiting disk stars (`m = 0.036` each) arranged in golden-angle spiral rings with disk tilt `+22°` and Keplerian softened circular orbital speeds.
  - *Galaxy B (gold/orange):* `1` massive galactic core (`m = 3.20`) starting at `(+1.65, -0.75, -0.18)` with velocity `(-0.58, +0.34, +0.05)` and `31` orbiting disk stars tilted at `-26°` in a prograde grazing-encounter configuration that produces dramatic tidal tails.
- **Hardware scaling & integrator settings:**
  - Physical positions scaled by `2²¹` into 32-bit signed integers; masses & softening (`ε = 0.26`, `ε²` encoded as custom `{exp8, mant24}` float) scaled by `2⁴²` so the hardware's 64-bit accumulators read back physical acceleration directly with `ash = -36` (`LSB = 2⁻³⁶`).
  - Driven for `220` host symplectic Leapfrog (kick-drift-kick) timesteps (`Δt = 0.028`, total simulated time `t = 6.16`) — matching the real GRAPE host/accelerator split since `nbody_grav` is a force-only engine — calling `nbody_grav` across `4` batches of `16` pipelines on every step (**`905,216` total hardware pairwise 3D force interactions** in `68,068` hardware cycles).

### What the Hardware Computes & Outputs
- **Hardware numerical accuracy:** Verified on step 0 against an independent double-precision `O(N²)` direct sum — worst relative 3D acceleration error across all 64 bodies is **`2.28 × 10⁻⁶`** (2.3 parts per million).
- **Physics behavior:** The two tilted rotating disks approach, undergo a dramatic core-to-core tidal collision at `t ≈ 1.7`, exchange captured halo stars between the two cores, and fling sweeping cyan and gold Antennae-style tidal tails into space while keeping maximum total-energy drift `|ΔE / E₀| ≤ 2.41%` across the entire merger.
- **Animated deep-space GIF (`400×400`, 56 frames with additive starlight glow & fading orbital trails):** [`nbody_galaxy_merger.gif`](nbody_grav/nbody_galaxy_merger.gif).
- **8-epoch contact sheet (`2×4` grid):** [`nbody_galaxy_strip.png`](nbody_grav/nbody_galaxy_strip.png) spanning Step `0` (`t = 0.00`) through Step `220` (`t = 6.16`).
- **Raw simulation logs:** [`nbody_traj.csv`](nbody_grav/nbody_traj.csv) (all 64 3D positions & velocities per snapshot) and [`nbody_energy.csv`](nbody_grav/nbody_energy.csv) (kinetic, potential, total energy, and relative drift).

---

## 7. `median5x5` — Streaming 5×5 Salt-and-Pepper Impulse Denoiser

- **RTL circuit:** [`benchmarks/median5x5/median5x5.sv`](../benchmarks/median5x5/median5x5.sv) — Free-running pixel-clock streaming `5×5` median filter (`W = 256` line width, 1 pixel/clock) using a 4-line shift chain and a 15-layer, 32-key Batcher odd-even merge sorting network (drops the 2-pixel border where a full `5×5` window does not fit).
- **Demo testbench:** [`benchmarks/median5x5/tb_demo_median.sv`](../benchmarks/median5x5/tb_demo_median.sv)

### Exact Input
- **Clean `256×256` 8-bit grayscale scene:** A synthetic coastal lighthouse-at-night illustration featuring a smooth night-sky gradient, crescent moon with atmospheric halo, sweeping diagonal searchlight beam, distant mountain silhouette, tapered horizontally striped cylindrical lighthouse tower with arched door and windows, keeper's cottage with a lit window and dark window, rocky cliff, and moonlit ocean wave reflections.
- **Corrupted hardware input:** Every pixel has a **25% probability** of being overwritten by extreme impulse noise (`12%` black `0`, `13%` white `255`), degrading the image to **`10.86 dB` PSNR** so fine structures are heavily obscured.

### What the Hardware Computes & Outputs
The noisy `256×256` raster stream passes through `median5x5` (`252×252 = 63,504` interior output pixels computed by the Batcher sorting network; the 2-pixel border dropped by the RTL is left black `0` with zero testbench fill). The testbench supports both single-pass execution and `+BAND=0..15` parallel 20-row overlapping bands (which produce bit-identical results because a `5×5` window only depends on `±2` neighboring rows).

- **Measured restoration:** Impulse noise is completely eliminated while sharp structural edges (moon crescent, striped tower, cottage roof & windows, ocean wave bands) remain crisp, boosting PSNR from **`10.86 dB → 27.40 dB` (`+16.54 dB`)**.
- **Individual `256×256` BMPs:** [`median_clean.bmp`](median5x5/median_clean.bmp), [`median_noisy.bmp`](median5x5/median_noisy.bmp), and [`median_denoised.bmp`](median5x5/median_denoised.bmp).
- **Comparison strip:** [`median_strip_labeled.png`](median5x5/median_strip_labeled.png) (and raw [`median_strip.bmp`](median5x5/median_strip.bmp)) showing *Clean 256×256 Scene | 25% Salt & Pepper Noise | RTL 5×5 Batcher Median*.

---

## 8. `census_stereo` — Dense 5×5 Census-Transform Stereo Depth Matcher

- **RTL circuit:** [`benchmarks/census_stereo/census_stereo.sv`](../benchmarks/census_stereo/census_stereo.sv) — Rectified stereo camera disparity matcher (`W = 128`, `D = 32` disparity range, 1 pixel-pair/clock): computes 24-bit `5×5` Census signatures (`neighbor < center`) on left and right streams, keeps a 32-pixel right-signature history, evaluates all 32 Hamming distances in parallel, and outputs the winner-take-all `(disp, cost)`.
- **Demo testbench:** [`benchmarks/census_stereo/tb_demo_stereo.sv`](../benchmarks/census_stereo/tb_demo_stereo.sv)

### Exact Input
- **Multi-depth 3D stereo geometry (`128×96` rectified pair, left-camera reference):**
  - Textured far background wall at disparity **`d = 4`**.
  - Mid-ground textured L-shaped platform/frame at disparity **`d = 11`**.
  - Foreground floating rectangular block on the right at disparity **`d = 20`**.
  - Foreground 3-tier concentric stepped circular pyramid in the center at disparities **`d = 16`** (outer ring), **`d = 21`** (middle ring), and **`d = 25`** (top disk).
- **Right-camera synthesis & radiometric offset:** Generated via Z-buffered forward projection (`x_R = x_L - d`, properly creating realistic disoccluded regions behind foreground edges) and then deliberately brightened by **`+18%` gain + `+6` DC offset + sensor noise**. Because the Census transform encodes only local relative ordering (`neighbor < center`), the hardware recovers depth accurately despite the strong camera exposure mismatch.

### What the Hardware Computes & Outputs
Streaming all `128×96 = 12,288` stereo pixel pairs produces `8,556` valid interior disparity outputs (`x = 33..125`, `y = 2..93`, leaving a dark left margin of `33` pixels where the full `D=32` disparity search window + `5×5` Census halo extends past the left frame border).

- **Measured accuracy:** `74.3%` exact disparity match (`6,355/8,556`) and **`75.6%` within `±1` disparity** (`6,469/8,556`) across all valid pixels — with the remaining errors visibly localized to the physically occluded left-edge shadow strips (background pixels visible in the left camera that are hidden behind foreground objects in the right camera, which single-pass stereo matchers cannot observe).
- **Individual `128×96` BMPs:** [`stereo_left.bmp`](census_stereo/stereo_left.bmp), [`stereo_right.bmp`](census_stereo/stereo_right.bmp), [`stereo_gt_disp.bmp`](census_stereo/stereo_gt_disp.bmp), [`stereo_rtl_disp_gray.bmp`](census_stereo/stereo_rtl_disp_gray.bmp), and [`stereo_rtl_disp_color.bmp`](census_stereo/stereo_rtl_disp_color.bmp).
- **Comparison strip (`2×` upscaled):** [`stereo_strip_labeled.png`](census_stereo/stereo_strip_labeled.png) (and raw [`stereo_strip.bmp`](census_stereo/stereo_strip.bmp)) showing *Left Camera | Right (+18% Exposure) | Ground Truth Depth | RTL Disparity (Gray) | RTL Disparity (Color)*.

---

## 9. `mandelbrot` — Fixed-Point Deep-Zoom Fractal Renderer

- **RTL circuit:** [`benchmarks/mandelbrot/mandelbrot.sv`](../benchmarks/mandelbrot/mandelbrot.sv) — Fixed-point Mandelbrot/Julia renderer (`LIMBS=2`, `UNITS=4` for fast simulation) with 9-stage pipelined iteration loops, Brent cycle detection, and hardware smooth-iteration interpolation over a loadable 1024-entry RGB palette RAM.
- **Demo testbench:** [`benchmarks/mandelbrot/tb_demo_mandelbrot.sv`](../benchmarks/mandelbrot/tb_demo_mandelbrot.sv)
- **What it computes & outputs:** Renders 16 `64×64` frames zooming `1.0× → 406.3×` into an embedded mini-Mandelbrot at `(-0.1528, 1.0397)` (`mandel_frame_00.bmp`..`mandel_frame_15.bmp`, [`mandelbrot_zoom.gif`](mandelbrot/mandelbrot_zoom.gif), [`mandelbrot_strip.png`](mandelbrot/mandelbrot_strip.png)).

---

## 10. `cgh_hologram` — Dual-Plane Fresnel Computer-Generated Hologram

- **RTL circuit:** [`benchmarks/cgh_hologram/cgh_hologram.sv`](../benchmarks/cgh_hologram/cgh_hologram.sv) — Systolic pixel array computing spherical-wave Fresnel sums and 26-clock CORDIC phase (kinoform) outputs (`COLS=8, ROWS=8, LANES=4, POINTS=128`).
- **Demo testbench:** [`benchmarks/cgh_hologram/tb_demo_hologram.sv`](../benchmarks/cgh_hologram/tb_demo_hologram.sv)
- **What it computes & outputs:** Synthesizes a `192×192` 8-bit kinoform phase hologram of a 76-point 3D two-plane cloud (near 5-point star at `rho1 = 0.00095`, far hollow square at `rho2 = 0.00045` with randomized initial phases). Discrete Fresnel back-propagation confirms `40.3×` near-plane and `10.0×` far-plane depth selectivity ([`hologram_strip.png`](cgh_hologram/hologram_strip.png), [`hologram_focus_sweep.gif`](cgh_hologram/hologram_focus_sweep.gif)).

---

## 11. `simt_gpu` — Programmable FP32 SIMT GPU 3D Ray-Tracing Shader

- **RTL circuit:** [`benchmarks/simt_gpu/simt_gpu.sv`](../benchmarks/simt_gpu/simt_gpu.sv) — Programmable SIMT processor (`CORES=1, LANES=8, WARPS=16`) with 64-bit ISA, FP32 FMA/FRSQ/FRCP, warp divergence stack, and on-chip global memory.
- **Demo testbench:** [`benchmarks/simt_gpu/tb_demo_shader.sv`](../benchmarks/simt_gpu/tb_demo_shader.sv)
- **What it computes & outputs:** Assembles and executes a 280-instruction FP32 3D ray-tracing kernel across 4,096 threads/frame, rendering an orbiting chrome-gold reflective sphere over an infinite checkerboard horizon with ray-traced cast shadows, Fresnel rim, and sky gradient across 8 frames—bit-exact against `gpu_model.py` (`simt_frame_00.bmp`..`simt_frame_07.bmp`, [`simt_raytracer.gif`](simt_gpu/simt_raytracer.gif), [`simt_raytracer_strip.png`](simt_gpu/simt_raytracer_strip.png)).

---

## 12. `cfd_euler_weno5` — 2D Compressible Euler Colliding Twin-Blast Wave

- **RTL circuit:** [`benchmarks/cfd_euler_weno5/cfd_euler_weno5.v`](../benchmarks/cfd_euler_weno5/cfd_euler_weno5.v) — 2D shock-capturing hydrodynamics solver (5th-order WENO5-JS, HLL Riemann flux, 3-stage SSP-RK3 in Q8.16 fixed-point, `NX=16, NY=16, PAR_X=4`).
- **Demo testbench:** [`benchmarks/cfd_euler_weno5/tb_demo_cfd.v`](../benchmarks/cfd_euler_weno5/tb_demo_cfd.v)
- **What it computes & outputs:** Evolves twin high-pressure blast cores over 20 SSP-RK3 steps (`max_dMass = 2.3e-5`, `max_dEnergy = 1.3e-5`, X/Y symmetry `< 3e-4`) as they expand, hollow into rarefaction cavities, collide into a central Mach-stem compression wall, split into transverse jets, and re-collide across the periodic boundaries ([`cfd_twin_blast.gif`](cfd_euler_weno5/cfd_twin_blast.gif), [`cfd_twin_blast_strip.png`](cfd_euler_weno5/cfd_twin_blast_strip.png)).

---

## 13. `fhp_lattice_gas` — 2D Hexagonal Lattice-Gas Wind Tunnel

- **RTL circuit:** [`benchmarks/fhp_lattice_gas/fhp_lattice_gas.sv`](../benchmarks/fhp_lattice_gas/fhp_lattice_gas.sv) — Single-cycle whole-lattice FHP-I hexagonal hydrodynamics cellular automaton with obstacle bounce-back and rule-30 chirality RNG (`ROWS=18, COLS=28`).
- **Demo testbench:** [`benchmarks/fhp_lattice_gas/tb_demo_windtunnel.sv`](../benchmarks/fhp_lattice_gas/tb_demo_windtunnel.sv)
- **What it computes & outputs:** Loads and unloads the lattice strictly via the shift-chain port (`sh_en`/`sh_in`/`sh_out`), driving a dense rightward particle shock past a solid circular cylinder between no-slip channel walls for 45 steps (16 frames, exact particle conservation `N=547, dP=0`), forming a bow-shock reflection, shadow wake, and converging rear jets ([`fhp_windtunnel.gif`](fhp_lattice_gas/fhp_windtunnel.gif), [`fhp_windtunnel_strip.png`](fhp_lattice_gas/fhp_windtunnel_strip.png)).

---

## 14. `qstate_sim` — 6-Qubit Grover Quantum Search & Measurement Collapse

- **RTL circuit:** [`benchmarks/qstate_sim/qstate_sim.sv`](../benchmarks/qstate_sim/qstate_sim.sv) — Quantum state-vector simulator supporting multi-controlled 2×2 gates, exact probabilities, and hardware projective measurement with renormalization (`N=6, LP=2`).
- **Demo testbench:** [`benchmarks/qstate_sim/tb_demo_grover.sv`](../benchmarks/qstate_sim/tb_demo_grover.sv)
- **What it computes & outputs:** Executes 6 Grover iterations (162 hardware gates, max amplitude error `< 8.5e-5`) amplifying target `|42>` (`|101010>`) from `1.56% → 99.68%`, then performs sequential hardware `MEASURE` collapse onto `|101010>` ([`grover_search.gif`](qstate_sim/grover_search.gif), [`grover_summary.png`](qstate_sim/grover_summary.png)).

---

## 15. `hh_neurons` — 2D Hodgkin-Huxley Cortical Traveling-Wave Sheet

- **RTL circuit:** [`benchmarks/hh_neurons/hh_neurons.sv`](../benchmarks/hh_neurons/hh_neurons.sv) — Biophysical Hodgkin-Huxley neuron array with interpolated `m/h/n` kinetics and exponential synaptic coupling (`LOGL=4, LOGM=3` = 128 neurons in a `16×8` cortical sheet).
- **Demo testbench:** [`benchmarks/hh_neurons/tb_demo_brainwave.sv`](../benchmarks/hh_neurons/tb_demo_brainwave.sv)
- **What it computes & outputs:** Stimulates a corner pacemaker and simulates 23.2 ms (580 steps, 186 spikes, `128/128` exact spike-count match against a double-precision HH ODE reference) as two full action-potential waves (`-72.2 mV → +39.8 mV`) sweep across the sheet ([`hh_cortical_wave.gif`](hh_neurons/hh_cortical_wave.gif), [`hh_dashboard.png`](hh_neurons/hh_dashboard.png)).

---

## 16. `sudoku_solver` — Single-Cycle Constraint-Propagation Solver

- **RTL circuit:** [`benchmarks/sudoku_solver/sudoku_solver.v`](../benchmarks/sudoku_solver/sudoku_solver.v) — Hardware Sudoku solver with single-cycle whole-board naked/hidden-single propagation, MRV selection tree, and BRAM backtracking stack (`BS=3`, `9×9`).
- **Demo testbench:** [`benchmarks/sudoku_solver/tb_demo_sudoku.v`](../benchmarks/sudoku_solver/tb_demo_sudoku.v)
- **What it computes & outputs:** Solves Arto Inkala's **AI Escargot** (23 givens) in exactly **88 clock cycles** (62 propagations, 10 MRV guesses, 5 backtracks, max stack depth 6), recording full 81-cell candidate masks every clock ([`sudoku_solve.gif`](sudoku_solver/sudoku_solve.gif), [`sudoku_strip.png`](sudoku_solver/sudoku_strip.png)).

---

## 17. `chess_movegen` — 12-Worker Parallel Bitboard Perft(3) Visualizer

- **RTL circuit:** [`benchmarks/chess_movegen/chess_movegen.sv`](../benchmarks/chess_movegen/chess_movegen.sv) — Default `NW=12` parallel legal chess move generator and `perft` engine with parallel-prefix sliding rays, pin/check masks, castling, en passant, and promotions.
- **Demo testbench:** [`benchmarks/chess_movegen/tb_demo_chess.sv`](../benchmarks/chess_movegen/tb_demo_chess.sv)
- **What it computes & outputs:** Computes exact `perft(3)` on **Kiwipete** (`48` moves, `97,862` nodes, `3,162` castles, `45` en passant in `5,063` cycles) and **CPW Pos 4** (`6` check-evasion moves, `9,467` nodes, `120` promotions in `919` cycles), bit-exact on all 54 root subtrees ([`chess_perft_viz.png`](chess_movegen/chess_perft_viz.png)).

---

## 18. `snn_aer` — 3-Core LIF Neuromorphic AER Sobel Edge Detector

- **RTL circuit:** [`benchmarks/snn_aer/snn_aer.v`](../benchmarks/snn_aer/snn_aer.v) — TrueNorth-style multi-core LIF spiking neural network with binary crossbars, 4 typed axon weights, and hardware AER spike routing (`NCORES=3, N=32`).
- **Demo testbench:** [`benchmarks/snn_aer/tb_demo_snn_edge.v`](../benchmarks/snn_aer/tb_demo_snn_edge.v)
- **What it computes & outputs:** Runs a genuine 2-layer spiking Sobel network over a `32×32` geometric scene (Core 0 horizontal edges + Core 1 vertical edges routing AER spikes to Core 2 combined edges), achieving `0` false spikes across all `737` flat pixels and `1,093` spikes across `182` edge pixels ([`snn_edge_viz.png`](snn_aer/snn_edge_viz.png)).

---

## Re-Running the Demos

Run [`demos/run_demos.sh`](run_demos.sh) from anywhere to compile, simulate, and build all labeled PNGs, GIFs, and plots (or pass specific demo names to run a subset):

```bash
# Run all 18 demos and build the gallery
./demos/run_demos.sh

# Or run a subset (use --list to see all demo names)
./demos/run_demos.sh qstate_sim sudoku_solver chess_movegen
```

Individual commands (from the repository root), followed by `python3 demos/make_gallery.py`:

```bash
# 1. Richardson-Lucy 64x64 Deconvolution
iverilog -g2005 -o /tmp/demo_rl.vvp \
  benchmarks/richardson_lucy_deconv/tb_demo_deconv.v \
  benchmarks/richardson_lucy_deconv/richardson_lucy_deconv.v
(cd demos/richardson_lucy_deconv && vvp -n /tmp/demo_rl.vvp)

# 2. AV1 CDEF + 7x7 Wiener Restoration (128x128)
iverilog -g2005 -o /tmp/demo_av1.vvp \
  benchmarks/av1_cdef_wiener/tb_demo_cdef_wiener.v \
  benchmarks/av1_cdef_wiener/av1_cdef_wiener.v
(cd demos/av1_cdef_wiener && vvp -n /tmp/demo_av1.vvp)

# 3. Ambisonic 3rd-Order HOA 3D Orbit WAV (1.50 s @ 24 kHz)
iverilog -g2005 -o /tmp/demo_hoa.vvp \
  benchmarks/ambisonic_hoa_dec/tb_demo_orbit_wav.v \
  benchmarks/ambisonic_hoa_dec/ambisonic_hoa_dec.v
(cd demos/ambisonic_hoa_dec && vvp -n /tmp/demo_hoa.vvp +N_SAMPLES=36000)

# 4. End-to-End mesh_skinning -> gpu_tile_raster_pipe (Static Camera, 16 frames)
iverilog -g2005 -o /tmp/demo_skin_gpu.vvp \
  benchmarks/mesh_skinning/tb_demo_skinned_gpu.v \
  benchmarks/mesh_skinning/mesh_skinning.v \
  benchmarks/gpu_tile_raster_pipe/gpu_tile_raster_pipe.v
(cd demos/mesh_skinning_gpu && seq 0 15 | xargs -P 8 -I{} vvp -n /tmp/demo_skin_gpu.vvp +FRAME={} +N_FRAMES=16)

# 5. GPU-Only Moving-Camera 3D Diorama Orbit (16 frames)
iverilog -g2005 -o /tmp/demo_gpu_orbit.vvp \
  benchmarks/gpu_tile_raster_pipe/tb_demo_camera_orbit.v \
  benchmarks/gpu_tile_raster_pipe/gpu_tile_raster_pipe.v
(cd demos/gpu_camera_orbit && seq 0 15 | xargs -P 8 -I{} vvp -n /tmp/demo_gpu_orbit.vvp +FRAME={} +N_FRAMES=16)

# 6. GRAPE Hardware N-Body Galaxy Collision (64 bodies x 220 Leapfrog steps)
iverilog -g2005 -I benchmarks/nbody_grav -o /tmp/demo_nbody.vvp \
  benchmarks/nbody_grav/tb_demo_galaxy.v \
  benchmarks/nbody_grav/nbody_grav.v
(cd demos/nbody_grav && vvp -n /tmp/demo_nbody.vvp)

# 7. Streaming 5x5 Median Filter (256x256; single-shot, or pass +BAND=0..15 in parallel)
iverilog -g2012 -o /tmp/demo_median.vvp \
  benchmarks/median5x5/tb_demo_median.sv \
  benchmarks/median5x5/median5x5.sv
(cd demos/median5x5 && vvp -n /tmp/demo_median.vvp)

# 8. Dense 5x5 Census Stereo Matcher (128x96, D=32)
iverilog -g2012 -o /tmp/demo_stereo.vvp \
  benchmarks/census_stereo/tb_demo_stereo.sv \
  benchmarks/census_stereo/census_stereo.sv
(cd demos/census_stereo && vvp -n /tmp/demo_stereo.vvp)

# Rebuild labeled PNG strips, animated GIFs, Ambisonic dashboard, and N-body visuals
python3 demos/make_gallery.py
```
