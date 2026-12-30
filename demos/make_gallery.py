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


if __name__ == "__main__":
    process_rl()
    process_av1()
    process_median()
    process_stereo()
    process_skinned_gpu()
    process_gpu_orbit()
    process_ambisonic()
    process_nbody()
