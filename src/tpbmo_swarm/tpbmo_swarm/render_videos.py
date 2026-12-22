#!/usr/bin/env python3
"""Render HD 1280x720 MP4 animations from real Gazebo Harmonic TP-BMO CSV logs,
with animated growing/shrinking territory circles, floating names/phases above
every TurtleBot, directional l-mate arrows, and a live side Iteration HUD.
"""

from __future__ import annotations

import csv
import json
import math
from pathlib import Path
from typing import Dict, List, Tuple

import cv2
import numpy as np
from PIL import Image, ImageDraw, ImageFont

ROLE_RGB = {
    'search': (205, 218, 238),
    'follow': (52, 152, 255),
    'perch':  (250, 185, 25),
    'source': (20, 218, 175),
    'leave':  (252, 122, 36),
    'landed': (46, 224, 130),
    'retired': (130, 140, 155),
}

ROBOT_RGB = [
    (231, 76, 60),
    (46, 134, 193),
    (243, 156, 18),
    (39, 174, 96),
    (142, 68, 173),
    (23, 162, 184),
]


def _load_font(size: int, bold: bool = False):
    candidates = [
        '/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf' if bold else '/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf',
        '/usr/share/fonts/truetype/liberation/LiberationSans-Bold.ttf' if bold else '/usr/share/fonts/truetype/liberation/LiberationSans-Regular.ttf',
    ]
    for p in candidates:
        if Path(p).exists():
            return ImageFont.truetype(p, size)
    return ImageFont.load_default()


def _build_arena_bg(sources: List[Dict], half_w: float, px: int) -> np.ndarray:
    xs = np.linspace(-half_w, half_w, px)
    ys = np.linspace(half_w, -half_w, px)  # top = +y
    XX, YY = np.meshgrid(xs, ys)
    Z = np.zeros_like(XX)
    for s in sources:
        d2 = (XX - s['x']) ** 2 + (YY - s['y']) ** 2
        Z += s['intensity'] / (1.0 + d2 / (s['scale_a'] ** 2))
    Z = np.clip(Z / max(1e-6, Z.max()), 0.0, 1.0)
    # Soft white -> rich violet gradient matching slides & Gazebo halos
    r = (244 - 135 * (Z ** 0.78)).astype(np.uint8)
    g = (245 - 170 * (Z ** 0.78)).astype(np.uint8)
    b = (252 - 58 * (Z ** 0.78)).astype(np.uint8)
    bg = np.stack([r, g, b], axis=-1)

    img = Image.fromarray(bg, mode='RGB')
    dr = ImageDraw.Draw(img)
    # 1m grid lines
    for gpos in range(-2, 3):
        u = int((gpos + half_w) / (2 * half_w) * px)
        v = int((half_w - gpos) / (2 * half_w) * px)
        dr.line([(u, 0), (u, px)], fill=(206, 210, 224), width=1)
        dr.line([(0, v), (px, v)], fill=(206, 210, 224), width=1)
    # Outer arena border
    dr.rectangle([0, 0, px - 1, px - 1], outline=(52, 58, 74), width=4)
    return np.array(img)


def _draw_dashed_circle(dr: ImageDraw.ImageDraw, cx: int, cy: int, rad: int,
                        color: Tuple[int, int, int, int], width: int = 2, dashes: int = 36):
    for k in range(dashes):
        a0 = 2.0 * math.pi * k / dashes
        a1 = a0 + 2.0 * math.pi * 0.55 / dashes
        pts = [
            (cx + rad * math.cos(a0), cy + rad * math.sin(a0)),
            (cx + rad * math.cos(a1), cy + rad * math.sin(a1)),
        ]
        dr.line(pts, fill=color, width=width)


def _draw_arrow(dr: ImageDraw.ImageDraw, x0: float, y0: float, x1: float, y1: float,
                color: Tuple[int, int, int, int], width: int = 3):
    dx, dy = x1 - x0, y1 - y0
    d = math.hypot(dx, dy)
    if d < 18:
        return
    ux, uy = dx / d, dy / d
    ex, ey = x1 - 14 * ux, y1 - 14 * uy
    sx, sy = x0 + 12 * ux, y0 + 12 * uy
    dr.line([(sx, sy), (ex, ey)], fill=color, width=width)
    hl = 11
    px_, py_ = -uy, ux
    dr.polygon([
        (ex, ey),
        (ex - hl * ux + 6 * px_, ey - hl * uy + 6 * py_),
        (ex - hl * ux - 6 * px_, ey - hl * uy - 6 * py_),
    ], fill=color)


def render_run_video(run_dir: Path, out_mp4: Path, title: str, fps: int = 20, substeps: int = 6):
    meta = json.loads((run_dir / 'run_metadata.json').read_text(encoding='utf-8'))
    with open(run_dir / 'robot_movements.csv', encoding='utf-8') as f:
        mov_rows = list(csv.DictReader(f))
    with open(run_dir / 'iterations_summary.csv', encoding='utf-8') as f:
        sum_rows = list(csv.DictReader(f))
    decl_rows = []
    decl_path = run_dir / 'declared_sources.csv'
    if decl_path.exists():
        with open(decl_path, encoding='utf-8') as f:
            decl_rows = list(csv.DictReader(f))
    decl_true_errs = [float(d['error_m']) for d in decl_rows if d.get('status') == 'true']

    n_bots = int(meta['n_robots'])
    half_w = float(meta['arena_width']) / 2.0
    sources = meta['sources']
    total_iters = len(sum_rows) - 1
    Rc = float(meta['params'].get('r0_frac', 0.25)) * float(meta['arena_width'])
    K = int(meta['params'].get('K', 3))
    ret_after = int(meta['params'].get('retire_after', 2))

    # Group robot rows by iteration
    by_it: Dict[int, Dict[int, Dict[str, str]]] = {}
    for r in mov_rows:
        it = int(r['iteration'])
        by_it.setdefault(it, {})[int(r['robot_id'])] = r

    W, H = 1280, 720
    arena_px = 640
    ax0, ay0 = 40, 40
    hud_x0 = 720
    hud_w = 520

    def w2p(x: float, y: float) -> Tuple[float, float]:
        u = ax0 + (x + half_w) / (2.0 * half_w) * arena_px
        v = ay0 + (half_w - y) / (2.0 * half_w) * arena_px
        return u, v

    def r2p(r: float) -> float:
        return r / (2.0 * half_w) * arena_px

    bg_arena = _build_arena_bg(sources, half_w, arena_px)
    f_title = _load_font(22, bold=True)
    f_big = _load_font(30, bold=True)
    f_med = _load_font(18, bold=True)
    f_sm = _load_font(15, bold=False)
    f_lbl = _load_font(13, bold=True)
    f_lbl_sm = _load_font(11, bold=False)

    out_mp4.parent.mkdir(parents=True, exist_ok=True)
    fourcc = cv2.VideoWriter_fourcc(*'mp4v')
    writer = cv2.VideoWriter(str(out_mp4), fourcc, fps, (W, H))

    trails: Dict[int, List[Tuple[float, float]]] = {i: [] for i in range(n_bots)}
    prev_r: Dict[int, float] = {}
    pulse_info: Dict[int, Tuple[int, int]] = {}  # bot_id -> (dir, frames_left)

    for it in range(total_iters + 1):
        curr_map = by_it[it]
        next_map = by_it[min(it + 1, total_iters)]
        srow = sum_rows[it]
        n_sub = 1 if it == total_iters else substeps

        # Detect radius grow/shrink at iteration boundary
        for i in range(n_bots):
            cr = float(curr_map[i]['territory_radius'])
            if i in prev_r and abs(cr - prev_r[i]) > 0.02:
                pulse_info[i] = (1 if cr > prev_r[i] else -1, substeps * 2)
            prev_r[i] = cr

        for sub in range(n_sub):
            alpha = sub / float(n_sub)
            base = Image.new('RGB', (W, H), (22, 26, 36))
            base.paste(Image.fromarray(bg_arena), (ax0, ay0))
            overlay = Image.new('RGBA', (W, H), (0, 0, 0, 0))
            od = ImageDraw.Draw(overlay)
            dr = ImageDraw.Draw(base)

            # Title above arena
            dr.text((ax0, 10), f'{title}  |  6×6 m Gazebo Harmonic TP-BMO',
                    font=f_med, fill=(235, 240, 250))

            # Draw interpolated states
            states = {}
            for i in range(n_bots):
                c = curr_map[i]
                n = next_map[i]
                x = float(c['x']) + alpha * (float(n['x']) - float(c['x']))
                y = float(c['y']) + alpha * (float(n['y']) - float(c['y']))
                rad = float(c['territory_radius']) + alpha * (float(n['territory_radius']) - float(c['territory_radius']))
                states[i] = (x, y, rad, c)
                if sub == 0:
                    trails[i].append(w2p(float(c['x']), float(c['y'])))

            # Territory circles first (under robots)
            for i in range(n_bots):
                x, y, rad, c = states[i]
                role = c['role']
                is_src = int(c['is_source']) == 1
                u, v = w2p(x, y)
                if role == 'landed' and not is_src:
                    continue
                draw_rad = Rc if (role == 'source' or (role == 'landed' and is_src)) else rad
                pr = int(r2p(draw_rad))
                col = ROLE_RGB['retired'] if (role == 'landed' and not is_src) else ROLE_RGB.get(role, (180, 180, 180))
                pdir, pleft = pulse_info.get(i, (0, 0))
                ring_w = 3
                if pleft > 0 and role not in ('source', 'landed'):
                    col = (25, 240, 120) if pdir > 0 else (255, 65, 130)
                    ring_w = 5
                    pulse_info[i] = (pdir, pleft - 1)
                bbox = [u - pr, v - pr, u + pr, v + pr]
                if role != 'leave':
                    od.ellipse(bbox, fill=(*col, 24), outline=(*col, 225), width=ring_w)
                else:
                    od.ellipse(bbox, outline=(*col, 180), width=2)
                if is_src and role in ('source', 'landed'):
                    _draw_dashed_circle(od, int(u), int(v), int(r2p(2.0 * Rc)), (18, 195, 155, 170), width=2)

            # Trails
            for i in range(n_bots):
                pts = trails[i]
                if len(pts) >= 2:
                    od.line(pts, fill=(*ROBOT_RGB[i % len(ROBOT_RGB)], 150), width=2)

            # Directional FOLLOW arrows
            for i in range(n_bots):
                x, y, rad, c = states[i]
                mate = int(c['mate_id'])
                if c['role'] == 'follow' and 0 <= mate < n_bots:
                    u0, v0 = w2p(x, y)
                    u1, v1 = w2p(states[mate][0], states[mate][1])
                    _draw_arrow(od, u0, v0, u1, v1, (38, 132, 255, 235), width=3)

            # True source markers (+)
            for s in sources:
                su, sv = w2p(s['x'], s['y'])
                od.line([(su - 11, sv), (su + 11, sv)], fill=(15, 15, 20, 255), width=4)
                od.line([(su, sv - 11), (su, sv + 11)], fill=(15, 15, 20, 255), width=4)
                od.text((su + 10, sv + 8), s['name'], font=f_lbl_sm, fill=(25, 25, 35, 255))

            # Robots + floating name/phase badges
            for i in range(n_bots):
                x, y, rad, c = states[i]
                role = c['role']
                is_src = int(c['is_source']) == 1
                u, v = w2p(x, y)
                rcol = ROBOT_RGB[i % len(ROBOT_RGB)]
                bcol = ROLE_RGB['retired'] if (role == 'landed' and not is_src) else ROLE_RGB.get(role, (200, 200, 200))

                if role == 'landed' and is_src:
                    od.polygon([(u, v - 14), (u + 14, v), (u, v + 14), (u - 14, v)],
                               fill=(*bcol, 255), outline=(10, 10, 15, 255), width=2)
                elif role == 'landed':
                    od.ellipse([u - 9, v - 9, u + 9, v + 9], fill=(*bcol, 235), outline=(255, 255, 255, 230), width=2)
                else:
                    od.ellipse([u - 11, v - 11, u + 11, v + 11], fill=(*rcol, 255), outline=(10, 10, 15, 255), width=2)
                    od.ellipse([u - 5, v - 5, u + 5, v + 5], fill=(*bcol, 255))

                # Crisp pill label floating above robot
                pdir, pleft = pulse_info.get(i, (0, 0))
                tag = ' [+]' if (pleft > 0 and pdir > 0) else (' [-]' if (pleft > 0 and pdir < 0) else '')
                if role == 'follow' and int(c['mate_id']) >= 0:
                    l1 = f"tb_{i} | FOLLOW -> tb_{int(c['mate_id'])}"
                elif role == 'perch':
                    l1 = f"tb_{i} | PERCH ({int(c['stable_count'])}/{K})"
                elif role == 'source':
                    l1 = f"tb_{i} | SOURCE (s={float(c['probe_sigma']):.3f}m)"
                elif role == 'leave':
                    l1 = f"tb_{i} | LEAVE ({int(c['turned_count'])}/{ret_after})"
                elif role == 'landed':
                    l1 = f"tb_{i} | {'LANDED SRC' if is_src else 'LANDED'}"
                else:
                    l1 = f"tb_{i} | SEARCH"
                l2 = f"r={rad:.2f}m{tag}  f={float(c['light_intensity']):.3f}"

                tw = max(od.textlength(l1, font=f_lbl), od.textlength(l2, font=f_lbl_sm)) + 16
                lx = max(ax0 + 4, min(ax0 + arena_px - tw - 4, u - tw / 2))
                ly = max(ay0 + 4, v - 48)
                od.rounded_rectangle([lx, ly, lx + tw, ly + 33], radius=6,
                                     fill=(16, 20, 30, 222), outline=(*bcol, 240), width=2)
                od.text((lx + 7, ly + 2), l1, font=f_lbl, fill=(*bcol, 255))
                od.text((lx + 7, ly + 17), l2, font=f_lbl_sm, fill=(225, 232, 245, 255))

            # Composite arena overlay
            comp = Image.alpha_composite(base.convert('RGBA'), overlay).convert('RGB')
            cd = ImageDraw.Draw(comp)

            # Right-side Live HUD Panel
            cd.rounded_rectangle([hud_x0, 40, hud_x0 + hud_w, 680], radius=14,
                                 fill=(32, 38, 52), outline=(72, 84, 112), width=2)
            cd.text((hud_x0 + 24, 58), 'TP-BMO LIVE STATUS HUD', font=f_title, fill=(240, 245, 255))
            cd.line([(hud_x0 + 24, 92), (hud_x0 + hud_w - 24, 92)], fill=(78, 90, 118), width=2)

            # Big Iteration Counter + Progress Bar
            cd.text((hud_x0 + 24, 108), f'Iteration: {it} / {total_iters}', font=f_big, fill=(46, 224, 175))
            bar_x0, bar_y0, bar_w, bar_h = hud_x0 + 24, 152, hud_w - 48, 16
            cd.rounded_rectangle([bar_x0, bar_y0, bar_x0 + bar_w, bar_y0 + bar_h], radius=8,
                                 fill=(20, 24, 34), outline=(78, 90, 118), width=1)
            prog = (it + alpha) / max(1, total_iters)
            pw = max(6, int(bar_w * min(1.0, prog)))
            cd.rounded_rectangle([bar_x0, bar_y0, bar_x0 + pw, bar_y0 + bar_h], radius=8,
                                 fill=(46, 210, 165))

            # Key live metrics (use declared true source count once sources land)
            n_decl_now = int(srow.get('n_declared_sources', 0))
            found_disp = max(int(srow['peaks_found']), min(len(sources), n_decl_now))
            err_disp = float(srow['min_dist_to_peaks'])
            if n_decl_now > 0 and decl_true_errs:
                err_disp = min(err_disp, min(decl_true_errs[:n_decl_now]))
            cd.text((hud_x0 + 24, 184), f"Sim Time: {float(srow['sim_time']):6.1f} s", font=f_med, fill=(220, 228, 242))
            cd.text((hud_x0 + 260, 184), f"Msgs/it: {int(srow['msgs_total'])}", font=f_med, fill=(220, 228, 242))
            cd.text((hud_x0 + 24, 216), f"Sources Found: {found_disp} / {len(sources)}",
                    font=f_med, fill=(105, 240, 180))
            cd.text((hud_x0 + 260, 216), f"Landed: {int(srow['landed_count'])} / {n_bots}",
                    font=f_med, fill=(250, 200, 90))
            cd.text((hud_x0 + 24, 248), f"Min Peak Err: {err_disp:.3f} m",
                    font=f_med, fill=(150, 200, 255))
            cd.text((hud_x0 + 275, 248), f"Max Light: {float(srow['max_light']):.3f}",
                    font=f_med, fill=(210, 175, 255))

            cd.line([(hud_x0 + 24, 286), (hud_x0 + hud_w - 24, 286)], fill=(78, 90, 118), width=2)
            cd.text((hud_x0 + 24, 298), 'Per-TurtleBot Live Telemetry', font=f_med, fill=(235, 240, 250))

            ry = 332
            for i in range(n_bots):
                c = curr_map[i]
                role = c['role']
                is_src = int(c['is_source']) == 1
                bcol = ROLE_RGB['retired'] if (role == 'landed' and not is_src) else ROLE_RGB.get(role, (200, 200, 200))
                cd.rounded_rectangle([hud_x0 + 24, ry, hud_x0 + hud_w - 24, ry + 42], radius=7,
                                     fill=(24, 29, 40), outline=bcol, width=2)
                role_txt = ('LANDED SRC' if is_src else 'LANDED (RET)') if role == 'landed' else role.upper()
                cd.ellipse([hud_x0 + 36, ry + 13, hud_x0 + 52, ry + 29], fill=ROBOT_RGB[i % len(ROBOT_RGB)])
                cd.text((hud_x0 + 62, ry + 10), f"tb_{i}  {role_txt:12s}", font=f_sm, fill=bcol)
                cd.text((hud_x0 + 265, ry + 10),
                        f"r={float(c['territory_radius']):.2f}m  d={float(c['dist_to_nearest_source']):.3f}m",
                        font=f_sm, fill=(215, 222, 236))
                ry += 50

            # Legend strip at bottom of HUD
            ly0 = 640
            leg = [('SEARCH', 'search'), ('FOLLOW', 'follow'), ('PERCH', 'perch'),
                   ('SOURCE', 'source'), ('LEAVE', 'leave'), ('LANDED', 'landed')]
            lx0 = hud_x0 + 24
            for name, key in leg:
                cd.ellipse([lx0, ly0 + 3, lx0 + 10, ly0 + 13], fill=ROLE_RGB[key])
                cd.text((lx0 + 14, ly0), name, font=f_lbl_sm, fill=(210, 218, 232))
                lx0 += 78

            frame = cv2.cvtColor(np.array(comp), cv2.COLOR_RGB2BGR)
            writer.write(frame)

    # Hold final frame for 2.5 seconds
    for _ in range(int(fps * 2.5)):
        writer.write(frame)

    writer.release()
    print(f'Rendered {out_mp4} ({out_mp4.stat().st_size / 1e6:.2f} MB)')


def main():
    base = Path('/home/siddhardha/Music/TP_BMO_WS/results')
    vdir = base / 'videos'
    render_run_video(
        base / 'gazebo_single_tpbmo',
        vdir / 'single_source_3bots.mp4',
        'Single Source (3 TurtleBots)',
        fps=20,
        substeps=6,
    )
    render_run_video(
        base / 'gazebo_dual_tpbmo',
        vdir / 'dual_source_6bots.mp4',
        'Dual Source A & B (6 TurtleBots)',
        fps=20,
        substeps=6,
    )


if __name__ == '__main__':
    main()
