#!/usr/bin/env python3
"""
Post-processes the raw BMP/WAV/CSV outputs written by the Verilog/SystemVerilog
demo testbenches into annotated high-contrast PNGs, animated GIFs, and an
Ambisonic 12-speaker dome energy + stereo waveform visualization.
"""
import csv
import math
import os
import wave
import numpy as np
from PIL import Image, ImageDraw, ImageFont

ROOT = os.path.dirname(os.path.abspath(__file__))


def load_font(size=14):
    for path in (
        "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf",
        "/usr/share/fonts/dejavu-sans-fonts/DejaVuSans-Bold.ttf",
        "/usr/share/fonts/liberation-sans/LiberationSans-Bold.ttf",
        "/usr/share/fonts/gnu-free/FreeSansBold.ttf",
    ):
        if os.path.exists(path):
            return ImageFont.truetype(path, size)
    return ImageFont.load_default()


def add_panel_labels(strip_bmp, out_png, labels, panel_w, gap=8, title=None):
    im = Image.open(strip_bmp).convert("RGB")
    w, h = im.size
    title_h = 34 if title else 0
    label_h = 28
    canvas = Image.new("RGB", (w, h + title_h + label_h), (18, 22, 30))
    canvas.paste(im, (0, title_h))
    draw = ImageDraw.Draw(canvas)
    f_title = load_font(17)
    f_lbl = load_font(14)

    if title:
        draw.text((12, 7), title, fill=(235, 240, 250), font=f_title)
    for idx, text in enumerate(labels):
        bx = gap + idx * (panel_w + gap)
        bbox = draw.textbbox((0, 0), text, font=f_lbl)
        tw = bbox[2] - bbox[0]
        tx = bx + (panel_w - tw) // 2
        draw.text((tx, title_h + h + 5), text, fill=(215, 225, 240), font=f_lbl)
    canvas.save(out_png)
    print(f"Wrote {out_png} ({canvas.size[0]}x{canvas.size[1]})")


def process_rl():
    d = os.path.join(ROOT, "richardson_lucy_deconv")
    strip = os.path.join(d, "rl_deconv_strip.bmp")
    if not os.path.exists(strip):
        return
    add_panel_labels(
        strip,
        os.path.join(d, "rl_deconv_strip_labeled.png"),
        ["Ground Truth", "Blurred (9x9 PSF)", "RL Iter 1", "RL Iter 5", "RL Iter 15", "RL Iter 30"],
        panel_w=256,
        title="richardson_lucy_deconv (RTL 64x64 Q4.12, 9x9 Elliptical PSF)",
    )
    # Build animated progression GIF: Blurred -> Iter 1 -> 5 -> 15 -> 30 -> Ground Truth
    seq = [
        ("rl_blurred.bmp", "Blurred Input (9x9 PSF)"),
        ("rl_iter01.bmp", "Hardware RL: Iter 1"),
        ("rl_iter05.bmp", "Hardware RL: Iter 5"),
        ("rl_iter15.bmp", "Hardware RL: Iter 15"),
        ("rl_iter30.bmp", "Hardware RL: Iter 30"),
        ("rl_gt.bmp", "Ground Truth Target"),
    ]
    frames = []
    font = load_font(15)
    for fn, cap in seq:
        p = os.path.join(d, fn)
        if not os.path.exists(p):
            continue
        im = Image.open(p).convert("RGB").resize((256, 256), Image.NEAREST)
        fr = Image.new("RGB", (272, 304), (18, 22, 30))
        fr.paste(im, (8, 8))
        dr = ImageDraw.Draw(fr)
        bb = dr.textbbox((0, 0), cap, font=font)
        dr.text(((272 - (bb[2] - bb[0])) // 2, 274), cap, fill=(230, 238, 250), font=font)
        frames.append(fr)
    if frames:
        gif_path = os.path.join(d, "rl_deconv_iters.gif")
        frames[0].save(
            gif_path,
            save_all=True,
            append_images=frames[1:],
            duration=[900, 650, 650, 750, 1200, 1100][: len(frames)],
            loop=0,
        )
        print(f"Wrote {gif_path}")


def process_av1():
    d = os.path.join(ROOT, "av1_cdef_wiener")
    strip = os.path.join(d, "av1_comparison_strip.bmp")
    if not os.path.exists(strip):
        return
    add_panel_labels(
        strip,
        os.path.join(d, "av1_comparison_strip_labeled.png"),
        ["Clean 10-bit Luma", "Ringing + Blur Input", "RTL CDEF Only", "RTL CDEF + 7x7 Wiener", "RTL 8-Dir Edge Map"],
        panel_w=256,
        title="av1_cdef_wiener (RTL 128x128 10-bit Luma, 2x2 Superblocks)",
    )


def process_median():
    d = os.path.join(ROOT, "median5x5")
    strip = os.path.join(d, "median_strip.bmp")
    if not os.path.exists(strip):
        return
    add_panel_labels(
        strip,
        os.path.join(d, "median_strip_labeled.png"),
        ["Clean 256x256 Scene", "25% Salt & Pepper Noise", "RTL 5x5 Batcher Median"],
        panel_w=256,
        title="median5x5 (RTL 256x256 Streaming 32-Key Batcher Odd-Even Merge)",
    )


def process_stereo():
    d = os.path.join(ROOT, "census_stereo")
    strip = os.path.join(d, "stereo_strip.bmp")
    if not os.path.exists(strip):
        return
    add_panel_labels(
        strip,
        os.path.join(d, "stereo_strip_labeled.png"),
        ["Left Camera", "Right (+18% Exposure)", "Ground Truth Depth", "RTL Disparity (Gray)", "RTL Disparity (Color)"],
        panel_w=256,
        title="census_stereo (RTL 128x96 5x5 Census Transform, D=32 Disparity Range)",
    )


def _render_anim_assets(d, prefix, gif_name, sheet_name, sheet_title, cell_fmt):
    frame_paths = sorted(
        os.path.join(d, f)
        for f in os.listdir(d)
        if f.startswith(prefix) and f.endswith(".bmp")
    )
    if not frame_paths:
        return
    gif_frames = [
        Image.open(fp).convert("RGB").resize((256, 256), Image.NEAREST)
        for fp in frame_paths
    ]

    gif_path = os.path.join(d, gif_name)
    gif_frames[0].save(
        gif_path,
        save_all=True,
        append_images=gif_frames[1:],
        duration=90,
        loop=0,
    )
    print(f"Wrote {gif_path} ({len(gif_frames)} frames)")

    # Keyframe contact sheet (8 evenly spaced frames in 2x4 grid)
    picks = [frame_paths[(i * len(frame_paths)) // 8] for i in range(min(8, len(frame_paths)))]
    gap = 8
    pw = 192
    grid_w = 4 * pw + 5 * gap
    grid_h = 2 * (pw + 22) + 3 * gap + 34
    sheet = Image.new("RGB", (grid_w, grid_h), (18, 22, 30))
    dr = ImageDraw.Draw(sheet)
    dr.text((12, 8), sheet_title, fill=(235, 240, 250), font=load_font(16))
    f_sm = load_font(13)
    for idx, fp in enumerate(picks):
        row, col = divmod(idx, 4)
        bx = gap + col * (pw + gap)
        by = 34 + gap + row * (pw + 22 + gap)
        im = Image.open(fp).convert("RGB").resize((pw, pw), Image.NEAREST)
        sheet.paste(im, (bx, by))
        fn_idx = int(os.path.basename(fp).split("_")[-1].split(".")[0])
        deg = int(fn_idx * 360 / len(frame_paths))
        cap = cell_fmt.format(i=fn_idx, deg=deg)
        bb = dr.textbbox((0, 0), cap, font=f_sm)
        dr.text((bx + (pw - (bb[2] - bb[0])) // 2, by + pw + 3), cap, fill=(210, 220, 235), font=f_sm)
    sheet_path = os.path.join(d, sheet_name)
    sheet.save(sheet_path)
    print(f"Wrote {sheet_path}")


def process_skinned_gpu():
    d = os.path.join(ROOT, "mesh_skinning_gpu")
    if not os.path.isdir(d):
        return
    _render_anim_assets(
        d,
        prefix="skinned_frame_",
        gif_name="skinned_mesh_gpu.gif",
        sheet_name="skinned_mesh_strip.png",
        sheet_title="mesh_skinning (4-Bone LBS) -> gpu_tile_raster_pipe (Static Camera)",
        cell_fmt="Frame {i:02d} (Flex {deg}°)",
    )


def process_gpu_orbit():
    d = os.path.join(ROOT, "gpu_camera_orbit")
    if not os.path.isdir(d):
        return
    _render_anim_assets(
        d,
        prefix="orbit_frame_",
        gif_name="gpu_camera_orbit.gif",
        sheet_name="gpu_camera_orbit_strip.png",
        sheet_title="gpu_tile_raster_pipe: Static 3D Diorama with Orbiting Camera",
        cell_fmt="Frame {i:02d} (Yaw {deg}°)",
    )


def process_ambisonic():
    d = os.path.join(ROOT, "ambisonic_hoa_dec")
    csv_path = os.path.join(d, "ambisonic_speaker_rms.csv")
    wav_path = os.path.join(d, "ambisonic_orbit_stereo.wav")
    if not (os.path.exists(csv_path) and os.path.exists(wav_path)):
        return

    rows = []
    with open(csv_path, newline="") as f:
        r = csv.DictReader(f)
        for row in r:
            rows.append(row)
    if not rows:
        return

    n_slices = len(rows)
    rms = np.zeros((12, n_slices), dtype=np.float64)
    times = np.zeros(n_slices, dtype=np.float64)
    for j, row in enumerate(rows):
        times[j] = float(row["time_s"])
        for s in range(12):
            rms[s, j] = float(row[f"s{s}"])

    # Load stereo WAV for L/R envelope waveform plot
    with wave.open(wav_path, "rb") as wf:
        sr = wf.getframerate()
        nfr = wf.getnframes()
        raw = np.frombuffer(wf.readframes(nfr), dtype=np.int16).reshape(-1, 2) / 32768.0

    # Render clean dark-theme dashboard PNG (960 x 540)
    W, H = 960, 540
    img = Image.new("RGB", (W, H), (16, 20, 28))
    dr = ImageDraw.Draw(img)
    f_title = load_font(17)
    f_sub = load_font(13)
    f_sm = load_font(11)

    dr.text(
        (18, 12),
        f"ambisonic_hoa_dec: 3rd-Order 16-ch HOA -> 12-Speaker 3D Dome ({nfr/sr:.2f}s @ {sr} Hz)",
        fill=(235, 240, 250),
        font=f_title,
    )

    # Top panel: 12-speaker RMS energy heatmap over time (shows 360-deg spatial sweep!)
    hx0, hy0, hw, hh = 105, 52, 820, 240
    dr.text((hx0, 35), "12-Speaker Icosahedron Dome RMS Energy Heatmap (Orbit: Front -> Left -> Back -> Right -> Front)", fill=(180, 200, 225), font=f_sub)
    rmax = max(float(rms.max()), 1e-6)
    row_h = hh // 12
    spk_labels = [
        "S0  +27°   0°",
        "S1  +27°  72°",
        "S2  +27° 144°",
        "S3  +27° 216°",
        "S4  +27° 288°",
        "S5  -27°  36°",
        "S6  -27° 108°",
        "S7  -27° 180°",
        "S8  -27° 252°",
        "S9  -27° 324°",
        "S10 +90° Zen",
        "S11 -90° Nad",
    ]
    for s in range(12):
        y0 = hy0 + s * row_h
        y1 = y0 + row_h - 2
        dr.text((14, y0 + 3), spk_labels[s], fill=(190, 200, 215), font=f_sm)
        for j in range(n_slices):
            x0 = hx0 + int(j * hw / n_slices)
            x1 = hx0 + int((j + 1) * hw / n_slices)
            v = min(1.0, (rms[s, j] / rmax) ** 0.75)
            # Magma-like colormap
            if v < 0.35:
                u = v / 0.35
                col = (int(22 + 95 * u), int(20 + 25 * u), int(48 + 115 * u))
            elif v < 0.70:
                u = (v - 0.35) / 0.35
                col = (int(117 + 125 * u), int(45 + 75 * u), int(163 - 85 * u))
            else:
                u = (v - 0.70) / 0.30
                col = (int(242 + 13 * u), int(120 + 130 * u), int(78 + 145 * u))
            dr.rectangle([x0, y0, x1, y1], fill=col)

    # Bottom panel: RTL Preset 1 Stereo Output Left (S0, cyan) vs Right (S1, coral) waveform
    wx0, wy0, ww, wh = 105, 326, 820, 180
    dr.text((wx0, 306), "RTL Preset 1 Direct Stereo Output — Left S0 (+70°, Cyan) vs Right S1 (-70°, Coral)", fill=(180, 200, 225), font=f_sub)
    dr.rectangle([wx0, wy0, wx0 + ww, wy0 + wh], fill=(22, 27, 38), outline=(55, 65, 85))
    mid_l = wy0 + wh // 4
    mid_r = wy0 + 3 * wh // 4
    dr.line([wx0, mid_l, wx0 + ww, mid_l], fill=(45, 55, 72))
    dr.line([wx0, mid_r, wx0 + ww, mid_r], fill=(45, 55, 72))
    dr.text((22, mid_l - 7), "Left S0", fill=(75, 220, 240), font=f_sub)
    dr.text((22, mid_r - 7), "Right S1", fill=(250, 135, 85), font=f_sub)

    peak = max(float(np.abs(raw).max()), 1e-6)
    amp = (wh // 4) - 8
    step = max(1, len(raw) // ww)
    for px in range(ww):
        i0 = px * step
        i1 = min(len(raw), i0 + step)
        if i0 >= len(raw):
            break
        l_lo, l_hi = float(raw[i0:i1, 0].min()) / peak, float(raw[i0:i1, 0].max()) / peak
        r_lo, r_hi = float(raw[i0:i1, 1].min()) / peak, float(raw[i0:i1, 1].max()) / peak
        dr.line([wx0 + px, int(mid_l - l_hi * amp), wx0 + px, int(mid_l - l_lo * amp)], fill=(65, 215, 240))
        dr.line([wx0 + px, int(mid_r - r_hi * amp), wx0 + px, int(mid_r - r_lo * amp)], fill=(250, 125, 75))

    # Time axis ticks
    dur = nfr / sr
    for k in range(5):
        tx = wx0 + int(k * ww / 4)
        lbl = f"{k * dur / 4:.2f}s ({k*90}°)"
        bb = dr.textbbox((0, 0), lbl, font=f_sm)
        tw = bb[2] - bb[0]
        off = 0 if k == 0 else (-tw if k == 4 else -tw // 2)
        dr.text((tx + off, wy0 + wh + 6), lbl, fill=(170, 180, 198), font=f_sm)

    out_png = os.path.join(d, "ambisonic_orbit_viz.png")
    img.save(out_png)
    print(f"Wrote {out_png}")


def process_nbody():
    d = os.path.join(ROOT, "nbody_grav")
    traj_path = os.path.join(d, "nbody_traj.csv")
    eng_path = os.path.join(d, "nbody_energy.csv")
    if not os.path.exists(traj_path):
        return

    # Load snapshots grouped by step
    snaps = {}
    times = {}
    with open(traj_path, newline="") as f:
        for row in csv.DictReader(f):
            st = int(row["step"])
            times[st] = float(row["time"])
            snaps.setdefault(st, []).append(
                (
                    int(row["id"]),
                    int(row["gal"]),
                    int(row["core"]),
                    float(row["x"]),
                    float(row["y"]),
                    float(row["z"]),
                )
            )
    steps = sorted(snaps.keys())
    if not steps:
        return

    edrift = {}
    if os.path.exists(eng_path):
        with open(eng_path, newline="") as f:
            for row in csv.DictReader(f):
                edrift[int(row["step"])] = float(row["rel_drift"])

    # Precompute 3D tilted view projection (slight 20-deg elevation tilt so 3D disk tilt reads cleanly)
    W, H = 400, 400
    extent = 4.2  # physical units [-extent, +extent]
    pitch = 0.28
    cp, sp = math.cos(pitch), math.sin(pitch)

    def proj(x, y, z):
        # Gentle 3D perspective-ish tilt
        yp = y * cp - z * sp
        zp = y * sp + z * cp
        sx = int((x / extent) * (W * 0.48) + W * 0.5)
        sy = int((-yp / extent) * (H * 0.48) + H * 0.5)
        return sx, sy, zp

    # Precompute tiny radial Gaussian glow kernels for stars and cores
    def make_kernel(rad, power=1.8):
        sz = 2 * rad + 1
        yy, xx = np.mgrid[-rad : rad + 1, -rad : rad + 1]
        r = np.sqrt(xx * xx + yy * yy) / float(rad)
        k = np.clip(1.0 - r, 0.0, 1.0) ** power
        return k

    k_star = make_kernel(5, 2.2)
    k_core = make_kernel(13, 2.4)
    k_trail = make_kernel(2, 1.6)

    def splat(buf, cx, cy, kern, color):
        rad = kern.shape[0] // 2
        x0, x1 = cx - rad, cx + rad + 1
        y0, y1 = cy - rad, cy + rad + 1
        bx0, bx1 = max(0, x0), min(W, x1)
        by0, by1 = max(0, y0), min(H, y1)
        if bx0 >= bx1 or by0 >= by1:
            return
        sub = kern[by0 - y0 : by1 - y0, bx0 - x0 : bx1 - x0]
        buf[by0:by1, bx0:bx1, 0] += sub * color[0]
        buf[by0:by1, bx0:bx1, 1] += sub * color[1]
        buf[by0:by1, bx0:bx1, 2] += sub * color[2]

    # Persistent fading trail buffer
    trail = np.zeros((H, W, 3), dtype=np.float32)
    f_hud = load_font(13)
    f_sm = load_font(11)
    gif_frames = []
    raw_frames = {}

    for idx, st in enumerate(steps):
        trail *= 0.84
        frame = trail.copy()
        # Subtle deep-space radial background glow
        frame[:, :, 0] += 0.025
        frame[:, :, 1] += 0.035
        frame[:, :, 2] += 0.070

        for pid, gal, core, x, y, z in snaps[st]:
            sx, sy, zp = proj(x, y, z)
            depth_b = max(0.65, min(1.20, 0.95 + 0.12 * zp))
            if gal == 0:
                star_col = (0.35 * depth_b, 0.82 * depth_b, 1.15 * depth_b)
                core_col = (0.75, 0.95, 1.35)
                tr_col = (0.06, 0.16, 0.28)
            else:
                star_col = (1.15 * depth_b, 0.72 * depth_b, 0.28 * depth_b)
                core_col = (1.35, 0.98, 0.65)
                tr_col = (0.28, 0.14, 0.04)

            splat(trail, sx, sy, k_trail, tr_col)
            if core:
                splat(frame, sx, sy, k_core, core_col)
                splat(frame, sx, sy, k_star, (1.1, 1.1, 1.1))
            else:
                splat(frame, sx, sy, k_star, star_col)

        # Tone-map (Reinhard-like soft shoulder) -> crisp RGB8
        rgb = np.clip(frame / (1.0 + 0.45 * frame), 0.0, 1.0)
        im = Image.fromarray((rgb * 255.0 + 0.5).astype(np.uint8), mode="RGB")
        raw_frames[st] = im.copy()

        dr = ImageDraw.Draw(im)
        t_val = times[st]
        de = edrift.get(st, 0.0)
        n_bod = len(snaps[st])
        dr.text((10, 8), f"nbody_grav RTL  |  {n_bod} Bodies (2 Colliding Galaxies)", fill=(220, 232, 248), font=f_hud)
        dr.text((10, H - 22), f"step {st:3d}  t={t_val:5.2f}   |dE/E0|={de:.4f}", fill=(175, 195, 220), font=f_sm)
        gif_frames.append(im)

    gif_path = os.path.join(d, "nbody_galaxy_merger.gif")
    gif_frames[0].save(
        gif_path,
        save_all=True,
        append_images=gif_frames[1:],
        duration=65,
        loop=0,
    )
    print(f"Wrote {gif_path} ({len(gif_frames)} frames)")

    # 8-epoch contact sheet (2x4 grid)
    pick_indices = [int(i * (len(steps) - 1) / 7) for i in range(8)]
    gap = 8
    pw = 220
    grid_w = 4 * pw + 5 * gap
    grid_h = 2 * (pw + 22) + 3 * gap + 34
    sheet = Image.new("RGB", (grid_w, grid_h), (14, 18, 26))
    dr = ImageDraw.Draw(sheet)
    n_bod = len(snaps[steps[0]])
    dr.text(
        (12, 8),
        f"nbody_grav (GRAPE Hardware Gravity Accelerator): {n_bod}-Body Galaxy Collision & Merger",
        fill=(235, 240, 250),
        font=load_font(16),
    )
    f_lbl = load_font(13)
    for idx, si in enumerate(pick_indices):
        st = steps[si]
        row, col = divmod(idx, 4)
        bx = gap + col * (pw + gap)
        by = 34 + gap + row * (pw + 22 + gap)
        tile = raw_frames[st].resize((pw, pw), Image.BILINEAR)
        sheet.paste(tile, (bx, by))
        cap = f"Step {st:3d} (t = {times[st]:.2f})"
        bb = dr.textbbox((0, 0), cap, font=f_lbl)
        dr.text((bx + (pw - (bb[2] - bb[0])) // 2, by + pw + 3), cap, fill=(210, 222, 240), font=f_lbl)

    sheet_path = os.path.join(d, "nbody_galaxy_strip.png")
    sheet.save(sheet_path)
    print(f"Wrote {sheet_path}")


def _colormap_inferno(v):
    """Map scalar array v in [0, 1] to uint8 RGB (inferno-like palette)."""
    v = np.clip(v, 0.0, 1.0)
    stops = np.array([0.0, 0.20, 0.45, 0.70, 0.90, 1.0], dtype=np.float64)
    cols = np.array(
        [
            [8, 6, 24],
            [68, 15, 118],
            [168, 42, 98],
            [237, 105, 37],
            [252, 198, 52],
            [254, 252, 212],
        ],
        dtype=np.float64,
    )
    out = np.zeros(v.shape + (3,), dtype=np.uint8)
    for c in range(3):
        out[..., c] = np.clip(np.interp(v, stops, cols[:, c]), 0, 255).astype(np.uint8)
    return out


def _colormap_viridis_cyan(v):
    """Map scalar array v in [0, 1] to uint8 RGB (deep-blue -> teal -> cyan -> gold)."""
    v = np.clip(v, 0.0, 1.0)
    stops = np.array([0.0, 0.25, 0.55, 0.80, 1.0], dtype=np.float64)
    cols = np.array(
        [
            [12, 18, 38],
            [24, 78, 138],
            [28, 168, 182],
            [155, 230, 145],
            [252, 244, 155],
        ],
        dtype=np.float64,
    )
    out = np.zeros(v.shape + (3,), dtype=np.uint8)
    for c in range(3):
        out[..., c] = np.clip(np.interp(v, stops, cols[:, c]), 0, 255).astype(np.uint8)
    return out


def _draw_arrow(draw, x0, y0, x1, y1, color, width=2, head_len=7, head_w=4):
    draw.line([x0, y0, x1, y1], fill=color, width=width)
    dx, dy = x1 - x0, y1 - y0
    L = math.hypot(dx, dy)
    if L < 1e-3:
        return
    ux, uy = dx / L, dy / L
    px, py = -uy, ux
    bx, by = x1 - ux * head_len, y1 - uy * head_len
    p1 = (x1, y1)
    p2 = (bx + px * head_w, by + py * head_w)
    p3 = (bx - px * head_w, by - py * head_w)
    draw.polygon([p1, p2, p3], fill=color)


# ---------------------------------------------------------------------------
# 9. mandelbrot — Deep-Zoom Fractal GIF + Contact Sheet
# ---------------------------------------------------------------------------
def process_mandelbrot():
    d = os.path.join(ROOT, "mandelbrot")
    if not os.path.isdir(d):
        return
    frame_paths = sorted(
        os.path.join(d, f)
        for f in os.listdir(d)
        if f.startswith("mandel_frame_") and f.endswith(".bmp")
    )
    if not frame_paths:
        return

    f_hud = load_font(13)
    gif_frames = []
    durations = []
    for idx, fp in enumerate(frame_paths):
        im = Image.open(fp).convert("RGB").resize((256, 256), Image.NEAREST)
        fr = Image.new("RGB", (272, 294), (14, 18, 26))
        fr.paste(im, (8, 8))
        dr = ImageDraw.Draw(fr)
        zoom = (1.0 / 0.67) ** idx
        cap = f"mandelbrot RTL  |  Frame {idx:02d}  ({zoom:6.1f}x zoom)"
        bb = dr.textbbox((0, 0), cap, font=f_hud)
        dr.text(((272 - (bb[2] - bb[0])) // 2, 270), cap, fill=(225, 235, 250), font=f_hud)
        gif_frames.append(fr)
        durations.append(750 if idx in (0, len(frame_paths) - 1) else 130)

    gif_path = os.path.join(d, "mandelbrot_zoom.gif")
    gif_frames[0].save(
        gif_path,
        save_all=True,
        append_images=gif_frames[1:],
        duration=durations,
        loop=0,
    )
    print(f"Wrote {gif_path} ({len(gif_frames)} frames)")

    # 2x4 contact sheet
    n = len(frame_paths)
    picks = [int(i * (n - 1) / 7) for i in range(min(8, n))]
    gap, pw = 8, 192
    sheet = Image.new("RGB", (4 * pw + 5 * gap, 2 * (pw + 22) + 3 * gap + 34), (16, 20, 28))
    dr = ImageDraw.Draw(sheet)
    dr.text(
        (12, 8),
        "mandelbrot (RTL Fixed-Point Fractal Engine, Smooth Palette): 1x -> 406x Zoom",
        fill=(235, 240, 250),
        font=load_font(15),
    )
    f_sm = load_font(13)
    for k, fi in enumerate(picks):
        row, col = divmod(k, 4)
        bx = gap + col * (pw + gap)
        by = 34 + gap + row * (pw + 22 + gap)
        tile = Image.open(frame_paths[fi]).convert("RGB").resize((pw, pw), Image.NEAREST)
        sheet.paste(tile, (bx, by))
        zoom = (1.0 / 0.67) ** fi
        cap = f"Frame {fi:02d} ({zoom:.1f}x)"
        bb = dr.textbbox((0, 0), cap, font=f_sm)
        dr.text((bx + (pw - (bb[2] - bb[0])) // 2, by + pw + 3), cap, fill=(210, 222, 240), font=f_sm)
    sheet_path = os.path.join(d, "mandelbrot_strip.png")
    sheet.save(sheet_path)
    print(f"Wrote {sheet_path}")


# ---------------------------------------------------------------------------
# 10. cgh_hologram — Kinoform Phase + Fresnel Dual-Depth Focal Sweep
# ---------------------------------------------------------------------------
def process_cgh_hologram():
    d = os.path.join(ROOT, "cgh_hologram")
    csv_path = os.path.join(d, "hologram_kinoform.csv")
    pts_path = os.path.join(d, "hologram_points.csv")
    if not os.path.exists(csv_path):
        return

    meta = {}
    rows = []
    with open(csv_path) as f:
        for line in f:
            line = line.strip()
            if not line:
                continue
            if line.startswith("#"):
                for tok in line[1:].strip().split(","):
                    if "=" in tok:
                        k, v = tok.split("=", 1)
                        meta[k.strip()] = float(v.strip())
            else:
                rows.append([int(x) for x in line.split(",")])
    phase = np.array(rows, dtype=np.float64)
    H, W = phase.shape
    rho1 = meta.get("rho1", 0.00095)
    rho2 = meta.get("rho2", 0.00045)

    # Complex wavefront U(x,y) = exp(i * 2*pi * phase / 256)
    U = np.exp(1j * 2.0 * np.pi * phase / 256.0)
    # Zero-padded 2D Fresnel back-propagation via FFT convolution
    P = 2 * W
    FU = np.fft.fft2(U, s=(P, P))
    ky = np.fft.fftfreq(P) * P  # integer lags in [-P/2, P/2)
    kx = np.fft.fftfreq(P) * P
    XX, YY = np.meshgrid(kx, ky)
    R2 = XX * XX + YY * YY

    def reconstruct(rho):
        # Matched filter: sum U(x,y) * exp(-i*2*pi*rho*((x-x')^2 + (y-y')^2))
        K = np.exp(-1j * 2.0 * np.pi * rho * R2)
        rec = np.fft.ifft2(FU * np.fft.fft2(K))[:H, :W]
        I = np.abs(rec) ** 2
        # Normalize using 99.8th percentile so bright focal points pop clearly
        scale = max(float(np.percentile(I, 99.85)), 1e-9)
        return np.clip((I / scale) ** 0.55, 0.0, 1.0)

    rec_z1 = reconstruct(rho1)
    rec_z2 = reconstruct(rho2)

    # Render Panel 1: 3D target point cloud map
    cloud_img = Image.new("RGB", (W, H), (10, 14, 24))
    cd = ImageDraw.Draw(cloud_img)
    if os.path.exists(pts_path):
        with open(pts_path, newline="") as f:
            for row in csv.DictReader(f):
                px = float(row["x"])
                py = float(row["y"])
                pid = int(row["plane_id"])
                col = (90, 235, 255) if pid == 1 else (255, 165, 70)
                cd.ellipse([px - 2.2, py - 2.2, px + 2.2, py + 2.2], fill=col)

    # Render Panel 2: RTL 8-bit Kinoform phase
    kino_rgb = _colormap_viridis_cyan(phase / 255.0)
    kino_img = Image.fromarray(kino_rgb, mode="RGB")

    # Render Panels 3 & 4: Near & Far Fresnel reconstructions
    z1_img = Image.fromarray(_colormap_inferno(rec_z1), mode="RGB")
    z2_img = Image.fromarray(_colormap_inferno(rec_z2), mode="RGB")

    # Build 4-panel labeled strip
    pw = 224
    gap = 10
    title_h, lbl_h = 36, 30
    strip_w = 4 * pw + 5 * gap
    strip_h = pw + title_h + lbl_h + gap
    strip = Image.new("RGB", (strip_w, strip_h), (16, 20, 28))
    dr = ImageDraw.Draw(strip)
    dr.text(
        (12, 8),
        f"cgh_hologram (RTL {W}x{H} 8-bit Kinoform, {int(meta.get('n_points', 76))} 3D Points): Dual-Plane Fresnel Focus",
        fill=(235, 240, 250),
        font=load_font(15),
    )
    panels = [
        (cloud_img, "3D Cloud (Cyan=Near, Gold=Far)"),
        (kino_img, "RTL 8-bit Kinoform Phase"),
        (z1_img, f"Focus Near z1 (rho={rho1:.5f})"),
        (z2_img, f"Focus Far z2 (rho={rho2:.5f})"),
    ]
    f_sm = load_font(13)
    for idx, (pim, cap) in enumerate(panels):
        bx = gap + idx * (pw + gap)
        strip.paste(pim.resize((pw, pw), Image.BILINEAR), (bx, title_h))
        bb = dr.textbbox((0, 0), cap, font=f_sm)
        dr.text((bx + (pw - (bb[2] - bb[0])) // 2, title_h + pw + 6), cap, fill=(215, 225, 242), font=f_sm)
    strip_path = os.path.join(d, "hologram_strip.png")
    strip.save(strip_path)
    print(f"Wrote {strip_path}")

    # Build focal-sweep GIF sweeping smoothly between z2 (square) and z1 (star)
    rhos_fwd = np.linspace(rho2 * 0.72, rho1 * 1.15, 14)
    rhos = np.concatenate([rhos_fwd, rhos_fwd[-2:0:-1]])
    f_hud = load_font(13)
    gif_frames = []
    durations = []
    for rval in rhos:
        rec = reconstruct(float(rval))
        im = Image.fromarray(_colormap_inferno(rec), mode="RGB").resize((256, 256), Image.BILINEAR)
        fr = Image.new("RGB", (272, 304), (14, 18, 26))
        fr.paste(im, (8, 8))
        dr = ImageDraw.Draw(fr)
        tag = ""
        dur = 100
        if abs(rval - rho1) < 0.000045:
            tag = " [NEAR STAR]"
            dur = 550
        elif abs(rval - rho2) < 0.000045:
            tag = " [FAR SQUARE]"
            dur = 550
        cap = f"rho = {rval:.5f}{tag}"
        bb = dr.textbbox((0, 0), cap, font=f_hud)
        col = (120, 245, 255) if tag else (220, 230, 245)
        dr.text(((272 - (bb[2] - bb[0])) // 2, 272), cap, fill=col, font=f_hud)
        gif_frames.append(fr)
        durations.append(dur)

    gif_path = os.path.join(d, "hologram_focus_sweep.gif")
    gif_frames[0].save(
        gif_path,
        save_all=True,
        append_images=gif_frames[1:],
        duration=durations,
        loop=0,
    )
    print(f"Wrote {gif_path} ({len(gif_frames)} frames)")


# ---------------------------------------------------------------------------
# 11. simt_gpu — Programmable FP32 SIMT Ray-Tracer GIF + Contact Sheet
# ---------------------------------------------------------------------------
def process_simt_gpu():
    d = os.path.join(ROOT, "simt_gpu")
    if not os.path.isdir(d):
        return
    _render_anim_assets(
        d,
        prefix="simt_frame_",
        gif_name="simt_raytracer.gif",
        sheet_name="simt_raytracer_strip.png",
        sheet_title="simt_gpu (RTL Programmable FP32 SIMT GPU): 280-Instr 3D Ray-Traced Sphere Shader",
        cell_fmt="Frame {i:02d} (Orbit {deg}°)",
    )


# ---------------------------------------------------------------------------
# 12. cfd_euler_weno5 — 2D Colliding Twin-Blast Wave GIF + Strip
# ---------------------------------------------------------------------------
def process_cfd_euler():
    d = os.path.join(ROOT, "cfd_euler_weno5")
    frames_csv = os.path.join(d, "cfd_frames.csv")
    stats_csv = os.path.join(d, "cfd_stats.csv")
    if not os.path.exists(frames_csv):
        return

    by_frame = {}
    max_x = max_y = 0
    with open(frames_csv, newline="") as f:
        for row in csv.DictReader(f):
            fr = int(row["frame"])
            x, y = int(row["x"]), int(row["y"])
            max_x = max(max_x, x)
            max_y = max(max_y, y)
            by_frame.setdefault(fr, []).append(
                (int(row["step"]), x, y, float(row["rho"]), float(row["u"]), float(row["v"]), float(row["p"]))
            )
    if not by_frame:
        return
    NX, NY = max_x + 1, max_y + 1

    stats = {}
    if os.path.exists(stats_csv):
        with open(stats_csv, newline="") as f:
            for row in csv.DictReader(f):
                stats[int(row["frame"])] = {
                    "step": int(row["step"]),
                    "mass": float(row["mass"]),
                    "energy": float(row["energy"]),
                    "max_p": float(row["max_p"]),
                    "max_mach": float(row["max_mach"]),
                }

    fids = sorted(by_frame.keys())
    p_grids, rho_grids, u_grids, v_grids = {}, {}, {}, {}
    for fr in fids:
        pg = np.zeros((NY, NX), dtype=np.float64)
        rg = np.zeros((NY, NX), dtype=np.float64)
        ug = np.zeros((NY, NX), dtype=np.float64)
        vg = np.zeros((NY, NX), dtype=np.float64)
        for step, x, y, rho, u, v, p in by_frame[fr]:
            pg[y, x] = p
            rg[y, x] = rho
            ug[y, x] = u
            vg[y, x] = v
        p_grids[fr], rho_grids[fr], u_grids[fr], v_grids[fr] = pg, rg, ug, vg

    # Use log-compressed pressure scale so both blast peak & later shock collisions pop cleanly
    p_lo, p_hi = 0.24, 3.6
    r_lo, r_hi = 0.35, 1.85
    pw = 224
    gap = 10
    f_hud = load_font(13)
    f_sm = load_font(11)
    mass0 = stats.get(fids[0], {}).get("mass", 1.0)

    gif_frames = []
    panel_imgs = {}
    for fr in fids:
        p_norm = np.log1p(np.maximum(p_grids[fr] - p_lo, 0.0) * 3.0) / math.log1p((p_hi - p_lo) * 3.0)
        r_norm = (rho_grids[fr] - r_lo) / (r_hi - r_lo)
        im_p = Image.fromarray(_colormap_inferno(p_norm), mode="RGB").resize((pw, pw), Image.BICUBIC)
        im_r = Image.fromarray(_colormap_viridis_cyan(r_norm), mode="RGB").resize((pw, pw), Image.BICUBIC)

        # Overlay velocity quiver arrows on density panel
        dr_r = ImageDraw.Draw(im_r)
        cell_px = pw / float(NX)
        for gy in range(0, NY, 2):
            for gx in range(0, NX, 2):
                uu = u_grids[fr][gy, gx]
                vv = v_grids[fr][gy, gx]
                spd = math.hypot(uu, vv)
                if spd > 0.06:
                    cx = (gx + 0.5) * cell_px
                    cy = (gy + 0.5) * cell_px
                    scale = min(14.0, spd * 14.0) / spd
                    _draw_arrow(dr_r, cx, cy, cx + uu * scale, cy + vv * scale, (245, 250, 255), width=1, head_len=4, head_w=2.5)

        panel_imgs[fr] = im_p
        canvas = Image.new("RGB", (2 * pw + 3 * gap, pw + 66), (14, 18, 26))
        canvas.paste(im_p, (gap, 34))
        canvas.paste(im_r, (2 * gap + pw, 34))
        dr = ImageDraw.Draw(canvas)
        st = stats.get(fr, {"step": fr, "mass": mass0, "max_p": float(p_grids[fr].max()), "max_mach": 0.0})
        dm = abs(st["mass"] - mass0) / max(mass0, 1e-9)
        dr.text(
            (gap, 8),
            f"cfd_euler_weno5 RTL  |  Step {st['step']}  |  max P={st['max_p']:.2f}  max M={st['max_mach']:.2f}  dM={dm:.1e}",
            fill=(232, 240, 252),
            font=f_hud,
        )
        dr.text((gap + 52, pw + 40), "Gas Pressure P (log)", fill=(235, 195, 145), font=f_sm)
        dr.text((2 * gap + pw + 34, pw + 40), "Density rho + Velocity Field", fill=(145, 225, 235), font=f_sm)
        gif_frames.append(canvas)

    gif_path = os.path.join(d, "cfd_twin_blast.gif")
    durs = [550 if i in (0, len(gif_frames) - 1) else 160 for i in range(len(gif_frames))]
    gif_frames[0].save(gif_path, save_all=True, append_images=gif_frames[1:], duration=durs, loop=0)
    print(f"Wrote {gif_path} ({len(gif_frames)} frames)")

    # 2x4 keyframe contact sheet (8 evenly spaced steps from start to finish)
    n_f = len(fids)
    picks = [fids[int(i * (n_f - 1) / 7)] for i in range(min(8, n_f))]
    sw, sgap = 192, 8
    strip = Image.new("RGB", (4 * sw + 5 * sgap, 2 * (sw + 22) + 3 * sgap + 34), (16, 20, 28))
    dr = ImageDraw.Draw(strip)
    dr.text(
        (12, 8),
        f"cfd_euler_weno5 (RTL 2D WENO5-JS + HLL + SSP-RK3, {n_f - 1} Steps): Colliding Twin-Blast",
        fill=(235, 240, 250),
        font=load_font(15),
    )
    f_lbl = load_font(12)
    for idx, fr in enumerate(picks):
        row, col = divmod(idx, 4)
        bx = sgap + col * (sw + sgap)
        by = 34 + sgap + row * (sw + 22 + sgap)
        strip.paste(panel_imgs[fr].resize((sw, sw), Image.BILINEAR), (bx, by))
        st = stats.get(fr, {"step": fr, "max_p": float(p_grids[fr].max()), "max_mach": 0.0})
        cap = f"Step {st['step']:2d} (P={st['max_p']:.2f}, M={st['max_mach']:.2f})"
        bb = dr.textbbox((0, 0), cap, font=f_lbl)
        dr.text((bx + (sw - (bb[2] - bb[0])) // 2, by + sw + 3), cap, fill=(210, 222, 240), font=f_lbl)
    strip_path = os.path.join(d, "cfd_twin_blast_strip.png")
    strip.save(strip_path)
    print(f"Wrote {strip_path}")


# ---------------------------------------------------------------------------
# 13. fhp_lattice_gas — Hexagonal Wind-Tunnel Cylinder Scattering GIF + Strip
# ---------------------------------------------------------------------------
def process_fhp_lattice_gas():
    d = os.path.join(ROOT, "fhp_lattice_gas")
    csv_path = os.path.join(d, "fhp_frames.csv")
    if not os.path.exists(csv_path):
        return

    frames = {}
    steps_map = {}
    max_r = max_c = 0
    with open(csv_path, newline="") as f:
        for row in csv.DictReader(f):
            fr = int(row["frame"])
            steps_map[fr] = int(row["step"])
            r, c = int(row["r"]), int(row["c"])
            max_r = max(max_r, r)
            max_c = max(max_c, c)
            frames.setdefault(fr, []).append((r, c, int(row["obs"]), int(row["p_mask"])))
    if not frames:
        return

    ROWS, COLS = max_r + 1, max_c + 1
    fids = sorted(frames.keys())
    # Hex unit vectors for directions 0=E, 1=NE, 2=NW, 3=W, 4=SW, 5=SE
    angles = np.arange(6) * (math.pi / 3.0)
    ex = np.cos(angles)
    ey = -np.sin(angles)  # image y points downward

    # 3x3 Gaussian-like spatial smoothing kernel for coarse-grained hydrodynamics
    k1 = np.array([1.0, 2.0, 1.0]) / 4.0
    K = np.outer(k1, k1)

    def smooth(arr, obs_mask):
        # Simple 2-pass masked blur so density & momentum fields read cleanly
        out = arr.copy()
        valid = (~obs_mask).astype(np.float64)
        for _ in range(2):
            num = np.zeros_like(out)
            den = np.zeros_like(out)
            for dr in (-1, 0, 1):
                for dc in (-1, 0, 1):
                    w = K[dr + 1, dc + 1]
                    num += w * np.roll(np.roll(out * valid, dr, axis=0), dc, axis=1)
                    den += w * np.roll(np.roll(valid, dr, axis=0), dc, axis=1)
            out = np.where(den > 1e-6, num / np.maximum(den, 1e-6), 0.0)
        return out

    pw, ph = 380, 240
    f_hud = load_font(13)
    f_sm = load_font(11)
    gif_frames = []
    raw_imgs = {}

    for fr in fids:
        dens = np.zeros((ROWS, COLS), dtype=np.float64)
        vx = np.zeros((ROWS, COLS), dtype=np.float64)
        vy = np.zeros((ROWS, COLS), dtype=np.float64)
        obs = np.zeros((ROWS, COLS), dtype=bool)
        tot_p = 0
        for r, c, ob, pm in frames[fr]:
            obs[r, c] = bool(ob)
            cnt = 0
            ux = uy = 0.0
            for b in range(6):
                if (pm >> b) & 1:
                    cnt += 1
                    ux += ex[b]
                    uy += ey[b]
            dens[r, c] = cnt
            vx[r, c] = ux
            vy[r, c] = uy
            tot_p += cnt

        sd = smooth(dens, obs)
        svx = smooth(vx, obs)
        svy = smooth(vy, obs)
        rgb = _colormap_inferno(np.clip(sd / 3.6, 0.0, 1.0))
        rgb[obs] = (92, 104, 122)

        im = Image.fromarray(rgb, mode="RGB").resize((pw, ph), Image.BICUBIC)
        # Re-stamp sharp obstacle silhouette
        obs_im = Image.fromarray((obs.astype(np.uint8) * 255), mode="L").resize((pw, ph), Image.NEAREST)
        obs_arr = np.array(obs_im) > 127
        im_arr = np.array(im)
        im_arr[obs_arr] = (96, 108, 128)
        im = Image.fromarray(im_arr, mode="RGB")

        dr_im = ImageDraw.Draw(im)
        sx = pw / float(COLS)
        sy = ph / float(ROWS)
        for r in range(2, ROWS - 2, 3):
            for c in range(1, COLS - 1, 3):
                if obs[r, c]:
                    continue
                ux, uy = svx[r, c], svy[r, c]
                spd = math.hypot(ux, uy)
                if spd > 0.14:
                    cx = (c + 0.5 * (r % 2) + 0.5) * sx
                    cy = (r + 0.5) * sy
                    sc = min(13.0, spd * 11.0) / spd
                    _draw_arrow(dr_im, cx, cy, cx + ux * sc, cy + uy * sc, (190, 245, 255), width=1, head_len=4, head_w=2.5)

        raw_imgs[fr] = im.copy()
        card = Image.new("RGB", (pw + 16, ph + 54), (14, 18, 26))
        card.paste(im, (8, 30))
        dr = ImageDraw.Draw(card)
        dr.text(
            (10, 7),
            f"fhp_lattice_gas RTL ({ROWS}x{COLS} Hex)  |  Step {steps_map[fr]:2d}  |  N={tot_p} (dP=0)",
            fill=(230, 238, 250),
            font=f_hud,
        )
        dr.text((10, ph + 34), "Coarse-grained particle density + momentum flow around cylinder", fill=(165, 185, 210), font=f_sm)
        gif_frames.append(card)

    gif_path = os.path.join(d, "fhp_windtunnel.gif")
    gif_frames[0].save(gif_path, save_all=True, append_images=gif_frames[1:], duration=130, loop=0)
    print(f"Wrote {gif_path} ({len(gif_frames)} frames)")

    # 2x4 contact sheet
    picks = [fids[int(i * (len(fids) - 1) / 7)] for i in range(min(8, len(fids)))]
    tw, th, gap = 220, 140, 8
    sheet = Image.new("RGB", (4 * tw + 5 * gap, 2 * (th + 22) + 3 * gap + 34), (16, 20, 28))
    dr = ImageDraw.Draw(sheet)
    dr.text(
        (12, 8),
        f"fhp_lattice_gas (RTL {ROWS}x{COLS} Hexagonal Cellular Automaton): Shock Scattering Around Cylinder",
        fill=(235, 240, 250),
        font=load_font(15),
    )
    for idx, fr in enumerate(picks):
        row, col = divmod(idx, 4)
        bx = gap + col * (tw + gap)
        by = 34 + gap + row * (th + 22 + gap)
        sheet.paste(raw_imgs[fr].resize((tw, th), Image.BILINEAR), (bx, by))
        cap = f"Step {steps_map[fr]:2d}"
        bb = dr.textbbox((0, 0), cap, font=f_sm)
        dr.text((bx + (tw - (bb[2] - bb[0])) // 2, by + th + 3), cap, fill=(210, 222, 240), font=f_sm)
    sheet_path = os.path.join(d, "fhp_windtunnel_strip.png")
    sheet.save(sheet_path)
    print(f"Wrote {sheet_path}")


# ---------------------------------------------------------------------------
# 14. qstate_sim — 6-Qubit Grover Quantum Search Animation + Summary
# ---------------------------------------------------------------------------
def process_qstate_sim():
    d = os.path.join(ROOT, "qstate_sim")
    evo_csv = os.path.join(d, "grover_evolution.csv")
    sum_csv = os.path.join(d, "grover_summary.csv")
    if not os.path.exists(evo_csv):
        return

    stages = {}
    labels = {}
    with open(evo_csv, newline="") as f:
        for row in csv.DictReader(f):
            st = int(row["stage"])
            labels[st] = row["label"]
            stages.setdefault(st, []).append(
                (int(row["state_idx"]), float(row["re"]), float(row["im"]), float(row["prob"]))
            )
    if not stages:
        return

    summary = {}
    if os.path.exists(sum_csv):
        with open(sum_csv, newline="") as f:
            for row in csv.DictReader(f):
                summary[int(row["stage"])] = {
                    "label": row["label"],
                    "target_prob": float(row["target_prob"]),
                    "theory_prob": float(row["theory_prob"]),
                    "max_amp_err": float(row["max_amp_err"]),
                    "norm_sum": float(row["norm_sum"]),
                    "measured_bits": int(row["measured_bits"]),
                }

    target = 42
    for v in summary.values():
        if v["measured_bits"] >= 0:
            target = v["measured_bits"]

    def draw_stage_chart(st, W=560, H=300):
        im = Image.new("RGB", (W, H), (14, 18, 26))
        dr = ImageDraw.Draw(im)
        f_t = load_font(14 if W >= 500 else 13)
        f_sm = load_font(11)
        sm = summary.get(st, {})
        tp = sm.get("target_prob", 0.0) * 100.0
        th = sm.get("theory_prob", 0.0) * 100.0
        lbl = labels.get(st, f"Stage {st}")
        title_str = f"qstate_sim (6-Qubit Grover) | Stage {st}: {lbl}" if W >= 500 else f"Stage {st}: {lbl}"
        dr.text((14, 10), title_str, fill=(235, 240, 250), font=f_t)
        if W >= 500:
            sub = f"Target |{target}> (|{target:06b}>): RTL P={tp:.2f}% (Theory {th:.2f}%)"
            if sm.get("measured_bits", -1) >= 0:
                sub += f"  MEAS=|{sm['measured_bits']:06b}>"
        else:
            sub = f"|{target}>: RTL {tp:.2f}% (Theory {th:.2f}%)"
            if sm.get("measured_bits", -1) >= 0:
                sub += f"  -> |{sm['measured_bits']:06b}>"
        dr.text((14, 30), sub, fill=(115, 235, 250), font=f_sm)

        x0, y0, pw, ph = 48, 54, W - 66, H - 94
        dr.rectangle([x0, y0, x0 + pw, y0 + ph], fill=(20, 26, 38), outline=(55, 68, 90))
        for pct in (0, 25, 50, 75, 100):
            yy = y0 + ph - int(ph * pct / 100.0)
            dr.line([x0, yy, x0 + pw, yy], fill=(34, 42, 58))
            dr.text((8, yy - 6), f"{pct:3d}%", fill=(150, 165, 185), font=f_sm)

        rows = sorted(stages[st], key=lambda t: t[0])
        n_states = len(rows)
        bw = pw / float(n_states)
        for idx, re, im_v, prob in rows:
            bh = max(1, int(prob * ph))
            bx0 = x0 + int(idx * bw) + 1
            bx1 = x0 + int((idx + 1) * bw) - 1
            if bx1 < bx0:
                bx1 = bx0
            col = (255, 200, 55) if idx == target else ((65, 195, 245) if re >= 0 else (235, 95, 130))
            dr.rectangle([bx0, y0 + ph - bh, bx1, y0 + ph], fill=col)

        for tick in (0, 16, 32, target, 48, 63):
            tx = x0 + int((tick + 0.5) * bw)
            col = (255, 215, 80) if tick == target else (160, 175, 195)
            dr.text((tx - 8, y0 + ph + 6), str(tick), fill=col, font=f_sm)
        dr.text((x0 + pw // 2 - 70, H - 20), "Basis State |0> .. |63>", fill=(175, 190, 210), font=f_sm)
        return im

    sids = sorted(stages.keys())
    gif_frames = [draw_stage_chart(st) for st in sids]
    durs = [700 if i in (0, len(sids) - 2, len(sids) - 1) else 480 for i in range(len(sids))]
    gif_path = os.path.join(d, "grover_search.gif")
    gif_frames[0].save(gif_path, save_all=True, append_images=gif_frames[1:], duration=durs, loop=0)
    print(f"Wrote {gif_path} ({len(gif_frames)} frames)")

    # 2x2 summary strip (Stages 0, 2, 6, 7)
    picks = [sids[0], sids[min(2, len(sids) - 1)], sids[min(6, len(sids) - 1)], sids[-1]]
    tw, th, gap = 420, 225, 10
    sheet = Image.new("RGB", (2 * tw + 3 * gap, 2 * th + 3 * gap + 34), (10, 14, 22))
    dr = ImageDraw.Draw(sheet)
    dr.text(
        (12, 8),
        "qstate_sim (RTL 6-Qubit Quantum State-Vector Simulator): Grover Search & Measurement Collapse",
        fill=(235, 240, 250),
        font=load_font(15),
    )
    for idx, st in enumerate(picks):
        row, col = divmod(idx, 2)
        im = draw_stage_chart(st, W=tw, H=th)
        sheet.paste(im, (gap + col * (tw + gap), 34 + gap + row * (th + gap)))
    sum_path = os.path.join(d, "grover_summary.png")
    sheet.save(sum_path)
    print(f"Wrote {sum_path}")


# ---------------------------------------------------------------------------
# 16. hh_neurons — 2D Cortical Wave GIF + Spike Raster/Trace Dashboard
# ---------------------------------------------------------------------------
def process_hh_neurons():
    d = os.path.join(ROOT, "hh_neurons")
    wave_csv = os.path.join(d, "hh_wave.csv")
    trace_csv = os.path.join(d, "hh_trace.csv")
    spikes_csv = os.path.join(d, "hh_spikes.csv")
    if not (os.path.exists(wave_csv) and os.path.exists(trace_csv)):
        return

    wave_frames = {}
    wave_t = {}
    max_x = max_y = 0
    with open(wave_csv, newline="") as f:
        for row in csv.DictReader(f):
            fr = int(row["frame"])
            wave_t[fr] = float(row["time_ms"])
            x, y = int(row["x"]), int(row["y"])
            max_x = max(max_x, x)
            max_y = max(max_y, y)
            wave_frames.setdefault(fr, []).append((x, y, float(row["v_mv"])))
    NX, NY = max_x + 1, max_y + 1

    tr_t, tr_v = [], []
    with open(trace_csv, newline="") as f:
        for row in csv.DictReader(f):
            tr_t.append(float(row["time_ms"]))
            tr_v.append(float(row["v_mv"]))
    tr_t = np.array(tr_t, dtype=np.float64)
    tr_v = np.array(tr_v, dtype=np.float64)

    spikes = []
    if os.path.exists(spikes_csv):
        with open(spikes_csv, newline="") as f:
            for row in csv.DictReader(f):
                spikes.append((float(row["time_ms"]), int(row["neuron_id"]), int(row["x"]), int(row["y"])))

    fids = sorted(wave_frames.keys())
    v_lo, v_hi = -75.0, 42.0
    W_card = 400
    hm_w, hm_h = 368, 184
    tr_h = 90
    f_hud = load_font(13)
    f_sm = load_font(11)
    t_max = max(float(tr_t[-1]), 1e-6)

    gif_frames = []
    hm_imgs = {}
    for fr in fids:
        grid = np.full((NY, NX), -65.0, dtype=np.float64)
        for x, y, v in wave_frames[fr]:
            grid[y, x] = v
        vn = np.clip((grid - v_lo) / (v_hi - v_lo), 0.0, 1.0)
        im_hm = Image.fromarray(_colormap_inferno(vn), mode="RGB").resize((hm_w, hm_h), Image.BICUBIC)
        hm_imgs[fr] = im_hm

        card = Image.new("RGB", (W_card, hm_h + tr_h + 70), (14, 18, 26))
        card.paste(im_hm, (16, 34))
        dr = ImageDraw.Draw(card)
        t_cur = wave_t[fr]
        dr.text((16, 10), f"hh_neurons RTL (16x8 Cortical Sheet)  |  t = {t_cur:5.2f} ms", fill=(235, 240, 250), font=f_hud)

        # Mark probe neuron (6,4) with small cyan reticle
        px = 16 + int((6.5 / NX) * hm_w)
        py = 34 + int((4.5 / NY) * hm_h)
        dr.ellipse([px - 6, py - 6, px + 6, py + 6], outline=(80, 240, 255), width=2)

        # Live probe oscilloscope trace below
        ox0, oy0, ow, oh = 16, 34 + hm_h + 22, hm_w, tr_h
        dr.text((ox0, oy0 - 15), "Probe Neuron (6,4) Membrane Potential V(t) [-75..+42 mV]", fill=(150, 225, 245), font=f_sm)
        dr.rectangle([ox0, oy0, ox0 + ow, oy0 + oh], fill=(20, 26, 38), outline=(55, 68, 90))
        pts = []
        for k in range(len(tr_t)):
            if tr_t[k] > t_cur + 1e-6:
                break
            xx = ox0 + int((tr_t[k] / t_max) * ow)
            yy = oy0 + oh - int(np.clip((tr_v[k] - v_lo) / (v_hi - v_lo), 0.0, 1.0) * (oh - 6)) - 3
            pts.append((xx, yy))
        if len(pts) >= 2:
            dr.line(pts, fill=(80, 235, 255), width=2)
        if pts:
            dr.ellipse([pts[-1][0] - 3, pts[-1][1] - 3, pts[-1][0] + 3, pts[-1][1] + 3], fill=(255, 235, 110))
        gif_frames.append(card)

    gif_path = os.path.join(d, "hh_cortical_wave.gif")
    gif_frames[0].save(gif_path, save_all=True, append_images=gif_frames[1:], duration=65, loop=0)
    print(f"Wrote {gif_path} ({len(gif_frames)} frames)")

    # Dashboard PNG: 6-frame wave strip + spike raster + full probe V(t)
    DW, DH = 920, 520
    dash = Image.new("RGB", (DW, DH), (14, 18, 26))
    dr = ImageDraw.Draw(dash)
    dr.text(
        (16, 10),
        f"hh_neurons (RTL 128-Neuron 2D Hodgkin-Huxley Sheet): Traveling Action-Potential Waves ({len(spikes)} Spikes)",
        fill=(235, 240, 250),
        font=load_font(15),
    )
    picks = [fids[int(i * (len(fids) - 1) / 5)] for i in range(6)]
    sw, sh, gap = 140, 74, 10
    for idx, fr in enumerate(picks):
        bx = 16 + idx * (sw + gap)
        dash.paste(hm_imgs[fr].resize((sw, sh), Image.BILINEAR), (bx, 40))
        cap = f"t={wave_t[fr]:.1f}ms"
        bb = dr.textbbox((0, 0), cap, font=f_sm)
        dr.text((bx + (sw - (bb[2] - bb[0])) // 2, 40 + sh + 3), cap, fill=(205, 218, 235), font=f_sm)

    # Spike raster panel (middle)
    rx0, ry0, rw, rh = 64, 152, DW - 84, 165
    dr.text((rx0, ry0 - 17), "Hardware AER Spike Raster (128 Neurons, X=0..15 Columns)", fill=(235, 195, 130), font=f_hud)
    dr.rectangle([rx0, ry0, rx0 + rw, ry0 + rh], fill=(20, 26, 38), outline=(55, 68, 90))
    for t_ms, nid, x, y in spikes:
        sx = rx0 + int((t_ms / t_max) * (rw - 2))
        sy = ry0 + rh - 2 - int((x * NY + y) / float(NX * NY) * (rh - 4))
        dr.rectangle([sx - 1, sy - 1, sx + 1, sy + 1], fill=(255, 190, 65))
    dr.text((10, ry0 + 4), "Col 15", fill=(165, 180, 200), font=f_sm)
    dr.text((10, ry0 + rh - 14), "Col 0", fill=(165, 180, 200), font=f_sm)

    # Probe V(t) oscilloscope (bottom)
    vx0, vy0, vw, vh = 64, 348, DW - 84, 140
    dr.text((vx0, vy0 - 17), f"Probe Neuron (6,4) Action Potentials (Vmin={tr_v.min():.1f} mV, Vmax={tr_v.max():.1f} mV)", fill=(115, 235, 250), font=f_hud)
    dr.rectangle([vx0, vy0, vx0 + vw, vy0 + vh], fill=(20, 26, 38), outline=(55, 68, 90))
    for mv in (-65, 0, 35):
        yy = vy0 + vh - int(((mv - v_lo) / (v_hi - v_lo)) * (vh - 8)) - 4
        dr.line([vx0, yy, vx0 + vw, yy], fill=(38, 48, 66))
        dr.text((12, yy - 6), f"{mv:+3d}mV", fill=(155, 170, 190), font=f_sm)
    pts = [
        (
            vx0 + int((tr_t[k] / t_max) * (vw - 2)),
            vy0 + vh - int(np.clip((tr_v[k] - v_lo) / (v_hi - v_lo), 0.0, 1.0) * (vh - 8)) - 4,
        )
        for k in range(len(tr_t))
    ]
    if len(pts) >= 2:
        dr.line(pts, fill=(80, 235, 255), width=2)
    for k in range(5):
        tx = vx0 + int(k * vw / 4)
        lbl = f"{k * t_max / 4:.1f}ms"
        bb = dr.textbbox((0, 0), lbl, font=f_sm)
        tw_lbl = bb[2] - bb[0]
        off = 0 if k == 0 else (-tw_lbl if k == 4 else -tw_lbl // 2)
        dr.text((tx + off, vy0 + vh + 5), lbl, fill=(165, 180, 200), font=f_sm)

    dash_path = os.path.join(d, "hh_dashboard.png")
    dash.save(dash_path)
    print(f"Wrote {dash_path}")


# ---------------------------------------------------------------------------
# 17. sudoku_solver — Cycle-by-Cycle Constraint-Propagation Solver GIF + Strip
# ---------------------------------------------------------------------------
def process_sudoku_solver():
    d = os.path.join(ROOT, "sudoku_solver")
    csv_path = os.path.join(d, "sudoku_trace.csv")
    if not os.path.exists(csv_path):
        return

    by_cyc = {}
    meta = {}
    with open(csv_path, newline="") as f:
        for row in csv.DictReader(f):
            cyc = int(row["cycle"])
            meta[cyc] = (row["event"], int(row["guesses"]), int(row["sp"]))
            by_cyc.setdefault(cyc, {})[int(row["cell"])] = (int(row["mask_hex"], 16), int(row["fixed_val"]))
    if not by_cyc:
        return

    cycs = sorted(by_cyc.keys())
    givens = {c for c, (m, v) in by_cyc[cycs[0]].items() if v > 0}

    def draw_board(cyc, size=360):
        ev, g_cnt, sp = meta[cyc]
        cells = by_cyc[cyc]
        margin = 14
        top_h = 46
        bot_h = 26
        im = Image.new("RGB", (size + 2 * margin, size + top_h + bot_h), (14, 18, 26))
        dr = ImageDraw.Draw(im)
        cell_px = size // 9
        bsize = cell_px * 9
        bx0 = margin + (size - bsize) // 2
        by0 = top_h

        ev_cols = {
            "INIT": (150, 175, 210),
            "PROPAGATE": (70, 210, 245),
            "GUESS": (255, 195, 65),
            "BACKTRACK": (245, 95, 105),
            "SOLVED": (75, 235, 140),
        }
        ecol = ev_cols.get(ev, (220, 230, 245))
        fixed_cnt = sum(1 for _, v in cells.values() if v > 0)
        if size >= 320:
            dr.text((margin, 8), f"sudoku_solver RTL  |  AI Escargot  |  Cycle {cyc:2d}", fill=(235, 240, 250), font=load_font(13))
            dr.text((margin, 26), f"{ev:10s}  G={g_cnt}  Stack={sp}  Fixed={fixed_cnt}/81", fill=ecol, font=load_font(12))
        else:
            dr.text((margin, 8), f"Cycle {cyc:2d}  |  {ev}", fill=ecol, font=load_font(13))
            dr.text((margin, 26), f"Guesses={g_cnt}  Stack={sp}  Fixed={fixed_cnt}/81", fill=(195, 210, 230), font=load_font(11))

        f_big = load_font(max(14, cell_px // 2 + 2))
        f_tiny = load_font(max(8, cell_px // 4))

        for r in range(9):
            for c in range(9):
                cid = r * 9 + c
                mask, val = cells.get(cid, (0, 0))
                x0 = bx0 + c * cell_px
                y0 = by0 + r * cell_px
                pop = bin(mask).count("1")
                if cid in givens:
                    bg = (32, 40, 56)
                elif val > 0:
                    bg = (22, 48, 42) if ev == "SOLVED" else (20, 42, 58)
                elif pop == 0:
                    bg = (95, 26, 34)
                elif pop == 2:
                    bg = (48, 40, 24)
                else:
                    bg = (18, 22, 32)
                dr.rectangle([x0, y0, x0 + cell_px, y0 + cell_px], fill=bg, outline=(46, 56, 74))

                if val > 0:
                    txt = str(val)
                    bb = dr.textbbox((0, 0), txt, font=f_big)
                    col = (242, 246, 255) if cid in givens else ((95, 250, 160) if ev == "SOLVED" else (90, 225, 255))
                    dr.text(
                        (x0 + (cell_px - (bb[2] - bb[0])) // 2, y0 + (cell_px - (bb[3] - bb[1])) // 2 - 2),
                        txt,
                        fill=col,
                        font=f_big,
                    )
                else:
                    # 3x3 candidate pencil marks
                    sub = cell_px / 3.0
                    for d_idx in range(9):
                        if (mask >> d_idx) & 1:
                            sr, sc = divmod(d_idx, 3)
                            cx = x0 + int((sc + 0.5) * sub)
                            cy = y0 + int((sr + 0.5) * sub)
                            pcol = (255, 200, 80) if pop == 2 else (130, 155, 190)
                            dr.text((cx - 3, cy - 5), str(d_idx + 1), fill=pcol, font=f_tiny)

        # Bold 3x3 box borders
        for k in range(0, 10, 3):
            xx = bx0 + k * cell_px
            yy = by0 + k * cell_px
            dr.line([xx, by0, xx, by0 + bsize], fill=(155, 175, 205), width=2)
            dr.line([bx0, yy, bx0 + bsize, yy], fill=(155, 175, 205), width=2)
        leg = "White=Given  Cyan=Prop  Amber=MRV  Green=Solved" if size >= 320 else "W=Given C=Prop A=MRV G=Solved"
        dr.text((margin, by0 + bsize + 6), leg, fill=(165, 182, 205), font=load_font(10))
        return im

    # Keep all interesting cycles (always keep INIT, GUESS, BACKTRACK, SOLVED, and every 2nd PROPAGATE)
    anim_cycs = []
    for c in cycs:
        ev = meta[c][0]
        if ev in ("INIT", "GUESS", "BACKTRACK", "SOLVED") or c % 2 == 0:
            anim_cycs.append(c)
    gif_frames = [draw_board(c, size=342) for c in anim_cycs]
    durs = []
    for c in anim_cycs:
        ev = meta[c][0]
        if ev == "SOLVED":
            durs.append(1600)
        elif ev == "INIT":
            durs.append(900)
        elif ev in ("GUESS", "BACKTRACK"):
            durs.append(360)
        else:
            durs.append(120)
    gif_path = os.path.join(d, "sudoku_solve.gif")
    gif_frames[0].save(gif_path, save_all=True, append_images=gif_frames[1:], duration=durs, loop=0)
    print(f"Wrote {gif_path} ({len(gif_frames)} frames)")

    # 2x3 contact sheet of 6 milestone cycles
    bt_cycs = [c for c in cycs if meta[c][0] == "BACKTRACK"]
    g_cycs = [c for c in cycs if meta[c][0] == "GUESS"]
    picks = [
        cycs[0],
        g_cycs[0] if g_cycs else cycs[len(cycs) // 5],
        bt_cycs[0] if bt_cycs else cycs[len(cycs) // 2],
        bt_cycs[-1] if len(bt_cycs) > 1 else cycs[(3 * len(cycs)) // 4],
        cycs[-2],
        cycs[-1],
    ]
    tiles = [draw_board(c, size=270) for c in picks]
    tw, th = tiles[0].size
    gap = 8
    sheet = Image.new("RGB", (3 * tw + 4 * gap, 2 * th + 3 * gap + 34), (10, 14, 22))
    dr = ImageDraw.Draw(sheet)
    dr.text(
        (12, 8),
        f"sudoku_solver (RTL Single-Cycle Propagation + MRV Backtracking): AI Escargot Solved in {cycs[-1]} Clocks",
        fill=(235, 240, 250),
        font=load_font(15),
    )
    for idx, tile in enumerate(tiles):
        row, col = divmod(idx, 3)
        sheet.paste(tile, (gap + col * (tw + gap), 34 + gap + row * (th + gap)))
    strip_path = os.path.join(d, "sudoku_strip.png")
    sheet.save(strip_path)
    print(f"Wrote {strip_path}")


# ---------------------------------------------------------------------------
# 18. chess_movegen — Parallel Bitboard Legal Move & Perft(3) Visualizer
# ---------------------------------------------------------------------------
def process_chess_movegen():
    d = os.path.join(ROOT, "chess_movegen")
    pos_csv = os.path.join(d, "chess_positions.csv")
    mv_csv = os.path.join(d, "chess_moves.csv")
    if not (os.path.exists(pos_csv) and os.path.exists(mv_csv)):
        return

    positions = []
    with open(pos_csv, newline="") as f:
        for row in csv.DictReader(f):
            positions.append(row)
    moves_by_pos = {}
    with open(mv_csv, newline="") as f:
        for row in csv.DictReader(f):
            pid = int(row["pos_id"])
            moves_by_pos.setdefault(pid, []).append(
                (row["from_sq"], row["to_sq"], row["promo"], int(row["subtree_count"]))
            )
    if not positions:
        return

    def parse_fen_board(fen):
        board = {}
        ranks = fen.split()[0].split("/")
        for ri, rstr in enumerate(ranks):
            rank = 7 - ri
            file_i = 0
            for ch in rstr:
                if ch.isdigit():
                    file_i += int(ch)
                else:
                    board[(file_i, rank)] = ch
                    file_i += 1
        return board

    def sq_to_xy(sq, bx0, by0, sq_px):
        f_i = ord(sq[0]) - ord("a")
        r_i = int(sq[1]) - 1
        return bx0 + (f_i + 0.5) * sq_px, by0 + (7 - r_i + 0.5) * sq_px

    pw, ph = 490, 560
    gap = 14
    canvas = Image.new("RGB", (len(positions) * pw + (len(positions) + 1) * gap, ph + 44), (12, 16, 24))
    dr = ImageDraw.Draw(canvas)
    dr.text(
        (14, 10),
        "chess_movegen (RTL 12-Worker Parallel Bitboard Perft Engine): Exact Depth-3 Legal Move Trees",
        fill=(235, 240, 250),
        font=load_font(16),
    )

    f_sub = load_font(14)
    f_sm = load_font(11)
    f_pc = load_font(20)
    f_coord = load_font(10)

    for idx, prow in enumerate(positions):
        pid = int(prow["pos_id"])
        bx_card = gap + idx * (pw + gap)
        by_card = 40
        dr.rectangle([bx_card, by_card, bx_card + pw, by_card + ph], fill=(18, 22, 32), outline=(48, 58, 78))

        mvs = moves_by_pos.get(pid, [])
        chk = " [IN CHECK]" if int(prow["in_check"]) else ""
        dr.text((bx_card + 12, by_card + 8), f"{prow['name']}{chk}  ({len(mvs)} legal moves)", fill=(235, 242, 255), font=f_sub)
        dr.text(
            (bx_card + 12, by_card + 28),
            f"perft({prow['depth']})={int(prow['total_nodes']):,}  cap={int(prow['captures']):,}  ep={prow['ep']}  castle={prow['castles']}  promo={prow['promotions']}  ({prow['cycles']} cyc)",
            fill=(150, 215, 240),
            font=f_sm,
        )

        # Draw 8x8 board
        sq_px = 44
        bpx = sq_px * 8
        bx0 = bx_card + (pw - bpx) // 2
        by0 = by_card + 52
        for r in range(8):
            for f_i in range(8):
                x0 = bx0 + f_i * sq_px
                y0 = by0 + (7 - r) * sq_px
                light = (r + f_i) % 2 == 1
                col = (58, 70, 92) if light else (34, 42, 58)
                dr.rectangle([x0, y0, x0 + sq_px, y0 + sq_px], fill=col)
        for i in range(8):
            dr.text((bx0 + i * sq_px + sq_px // 2 - 3, by0 + bpx + 2), chr(ord("a") + i), fill=(150, 165, 185), font=f_coord)
            dr.text((bx0 - 12, by0 + (7 - i) * sq_px + sq_px // 2 - 5), str(i + 1), fill=(150, 165, 185), font=f_coord)

        # Draw legal move arrows colored by subtree size (and gold for castle/promo)
        max_sub = max((m[3] for m in mvs), default=1)
        for fsq, tsq, promo, cnt in sorted(mvs, key=lambda t: t[3]):
            x0, y0 = sq_to_xy(fsq, bx0, by0, sq_px)
            x1, y1 = sq_to_xy(tsq, bx0, by0, sq_px)
            frac = cnt / float(max_sub)
            is_castle = fsq == "e1" and tsq in ("g1", "c1")
            if promo != "-" or is_castle:
                col = (255, 215, 65)
                w = 3
            else:
                col = (int(55 + 195 * frac), int(155 + 75 * (1 - abs(frac - 0.5))), int(245 - 155 * frac))
                w = 2 if frac > 0.45 else 1
            # Shorten endpoints slightly so arrowheads sit cleanly in target square
            dx, dy = x1 - x0, y1 - y0
            L = math.hypot(dx, dy)
            if L > 12:
                x0s, y0s = x0 + dx / L * 7, y0 + dy / L * 7
                x1s, y1s = x1 - dx / L * 9, y1 - dy / L * 9
                _draw_arrow(dr, x0s, y0s, x1s, y1s, col, width=w, head_len=6, head_w=3.5)

        # Draw chess pieces on top
        board = parse_fen_board(prow["fen"])
        for (f_i, r), pc in board.items():
            cx = bx0 + int((f_i + 0.5) * sq_px)
            cy = by0 + int((7 - r + 0.5) * sq_px)
            is_white = pc.isupper()
            fill_c = (242, 246, 255) if is_white else (22, 26, 36)
            out_c = (20, 26, 38) if is_white else (220, 175, 115)
            txt_c = (18, 24, 34) if is_white else (248, 224, 178)
            dr.ellipse([cx - 14, cy - 14, cx + 14, cy + 14], fill=fill_c, outline=out_c, width=2)
            ch = pc.upper()
            bb = dr.textbbox((0, 0), ch, font=f_pc)
            dr.text((cx - (bb[2] - bb[0]) // 2, cy - (bb[3] - bb[1]) // 2 - 2), ch, fill=txt_c, font=f_pc)

        # Bottom mini bar chart of Top 8 root moves by subtree size
        top_mvs = sorted(mvs, key=lambda t: -t[3])[:6]
        by_bar = by0 + bpx + 24
        dr.text((bx_card + 14, by_bar), "Top Root Moves (Perft-3 Subtree Nodes):", fill=(195, 210, 232), font=f_sm)
        bar_w_max = pw - 165
        for k, (fsq, tsq, promo, cnt) in enumerate(top_mvs):
            yy = by_bar + 17 + k * 17
            mlbl = f"{fsq}{tsq}{'' if promo == '-' else '=' + promo}"
            dr.text((bx_card + 14, yy), f"{mlbl:6s}", fill=(225, 235, 250), font=f_sm)
            bw = max(4, int(cnt / float(max_sub) * bar_w_max))
            dr.rectangle([bx_card + 70, yy + 2, bx_card + 70 + bw, yy + 13], fill=(75, 200, 245))
            dr.text((bx_card + 76 + bw, yy), f"{cnt:,}", fill=(185, 205, 225), font=f_sm)

    out_path = os.path.join(d, "chess_perft_viz.png")
    canvas.save(out_path)
    print(f"Wrote {out_path}")


# ---------------------------------------------------------------------------
# 19. snn_aer — Spiking Neuromorphic 2D Sobel Edge Detector Dashboard
# ---------------------------------------------------------------------------
def process_snn_aer():
    d = os.path.join(ROOT, "snn_aer")
    edges_csv = os.path.join(d, "snn_edges.csv")
    raster_csv = os.path.join(d, "snn_raster.csv")
    if not os.path.exists(edges_csv):
        return

    rows = []
    max_x = max_y = 0
    with open(edges_csv, newline="") as f:
        for row in csv.DictReader(f):
            x, y = int(row["x"]), int(row["y"])
            max_x, max_y = max(max_x, x), max(max_y, y)
            rows.append((x, y, int(row["input_val"]), int(row["spikes_h"]), int(row["spikes_v"]), int(row["spikes_comb"])))
    if not rows:
        return
    W_img, H_img = max_x + 1, max_y + 1
    inp = np.zeros((H_img, W_img), dtype=np.float64)
    sh = np.zeros((H_img, W_img), dtype=np.float64)
    sv = np.zeros((H_img, W_img), dtype=np.float64)
    sc = np.zeros((H_img, W_img), dtype=np.float64)
    for x, y, iv, h_s, v_s, c_s in rows:
        inp[y, x] = iv / 255.0
        sh[y, x] = h_s
        sv[y, x] = v_s
        sc[y, x] = c_s

    im_in = Image.fromarray((inp * 255.0).astype(np.uint8), mode="L").convert("RGB")
    im_h = Image.fromarray(_colormap_viridis_cyan(sh / max(sh.max(), 1.0)), mode="RGB")
    im_v = Image.fromarray(_colormap_viridis_cyan(sv / max(sv.max(), 1.0)), mode="RGB")
    im_c = Image.fromarray(_colormap_inferno(sc / max(sc.max(), 1.0)), mode="RGB")

    pw = 192
    gap = 12
    DW = 4 * pw + 5 * gap
    raster_h = 140
    DH = 38 + pw + 32 + raster_h + 44
    dash = Image.new("RGB", (DW, DH), (14, 18, 26))
    dr = ImageDraw.Draw(dash)
    dr.text(
        (12, 9),
        "snn_aer (RTL 3-Core LIF Neuromorphic Network): Hardware AER-Routed 2D Sobel Edge Detection",
        fill=(235, 240, 250),
        font=load_font(14),
    )
    f_sm = load_font(12)
    f_xs = load_font(11)
    panels = [
        (im_in, "Input Scene (32x32)"),
        (im_h, f"Core 0: H-Edge ({int(sh.sum())} spk)"),
        (im_v, f"Core 1: V-Edge ({int(sv.sum())} spk)"),
        (im_c, f"Core 2: AER Comb ({int(sc.sum())} spk)"),
    ]
    for idx, (pim, cap) in enumerate(panels):
        bx = gap + idx * (pw + gap)
        dash.paste(pim.resize((pw, pw), Image.NEAREST), (bx, 38))
        bb = dr.textbbox((0, 0), cap, font=f_sm)
        dr.text((bx + (pw - (bb[2] - bb[0])) // 2, 38 + pw + 6), cap, fill=(215, 226, 242), font=f_sm)

    # Bottom AER Spike Raster
    rx0, ry0, rw, rh = 96, 38 + pw + 48, DW - 114, raster_h
    dr.text((rx0, ry0 - 18), "Sample Hardware AER Spike Raster (Core 0=Cyan, Core 1=Amber, Core 2=Coral; 1-Tick Synaptic Delay)", fill=(180, 205, 230), font=f_sm)
    dr.rectangle([rx0, ry0, rx0 + rw, ry0 + rh], fill=(20, 26, 38), outline=(55, 68, 90))
    core_cols = {0: (75, 220, 245), 1: (255, 195, 65), 2: (255, 105, 95)}
    core_lbls = ["Core 0 (H)", "Core 1 (V)", "Core 2 (Comb)"]
    band_h = rh // 3
    for ci in range(3):
        yy = ry0 + ci * band_h
        if ci > 0:
            dr.line([rx0, yy, rx0 + rw, yy], fill=(42, 52, 70))
        dr.text((8, yy + band_h // 2 - 6), core_lbls[ci], fill=core_cols[ci], font=f_xs)

    if os.path.exists(raster_csv):
        evts = []
        with open(raster_csv, newline="") as f:
            for row in csv.DictReader(f):
                evts.append((int(row["tick"]), int(row["core"]), int(row["neuron"]), int(row["x"]), int(row["y"])))
        max_tick = max((e[0] for e in evts), default=10)
        for tick, core, neur, x, y in evts:
            # Spread events cleanly by (tick + x/32) so both tick delay and spatial edge structure are visible
            u = ((tick - 1) + x / 32.0) / float(max(max_tick, 1))
            sx = rx0 + int(np.clip(u, 0.0, 0.995) * (rw - 4)) + 2
            sy = ry0 + core * band_h + 4 + int((neur / 32.0) * (band_h - 8))
            dr.rectangle([sx - 1, sy - 2, sx + 1, sy + 2], fill=core_cols.get(core, (230, 230, 230)))
        for t in range(1, max_tick + 1):
            tx = rx0 + int(((t - 1) / float(max_tick)) * rw)
            dr.text((tx + 2, ry0 + rh + 4), f"T{t}", fill=(155, 170, 190), font=f_xs)

    out_path = os.path.join(d, "snn_edge_viz.png")
    dash.save(out_path)
    print(f"Wrote {out_path}")


if __name__ == "__main__":
    process_rl()
    process_av1()
    process_median()
    process_stereo()
    process_skinned_gpu()
    process_gpu_orbit()
    process_ambisonic()
    process_nbody()
    process_mandelbrot()
    process_cgh_hologram()
    process_simt_gpu()
    process_cfd_euler()
    process_fhp_lattice_gas()
    process_qstate_sim()
    process_hh_neurons()
    process_sudoku_solver()
    process_chess_movegen()
    process_snn_aer()
