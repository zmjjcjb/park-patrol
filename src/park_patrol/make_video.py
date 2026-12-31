"""合成 1920×1080 25fps H.264 演示视频: 公园无人巡游车演示视频.mp4"""
import argparse
import csv
import math
import subprocess
import sys
from functools import lru_cache
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFont

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from park_patrol import layout as L

BG = (14, 23, 34)
CARD = (22, 34, 48)
BORDER = (46, 66, 88)
WHITE = (242, 246, 252)
MUTED = (154, 174, 194)
MINT = (78, 232, 192)
CYAN = (96, 206, 255)
AMBER = (255, 186, 82)
RED = (255, 102, 92)
EMERALD = (42, 170, 128)


@lru_cache(None)
def get_font(size: int, bold: bool = False):
    fn = "NotoSansCJK-Bold.ttc" if bold else "NotoSansCJK-Regular.ttc"
    return ImageFont.truetype(f"/usr/share/fonts/opentype/noto/{fn}", size, index=2)


@lru_cache(None)
def get_mono(size: int, bold: bool = True):
    fn = "DejaVuSansMono-Bold.ttf" if bold else "DejaVuSansMono.ttf"
    return ImageFont.truetype(f"/usr/share/fonts/truetype/dejavu/{fn}", size)


def draw_text(draw, xy, text, size=22, color=WHITE, bold=False, anchor="lm", mono=False):
    f = get_mono(size, bold) if mono else get_font(size, bold)
    draw.text(xy, text, font=f, fill=color, anchor=anchor)


def load_telemetry(run_dir: Path):
    rows = []
    with (run_dir / "telemetry.csv").open("r", encoding="utf-8") as f:
        for r in csv.DictReader(f):
            rows.append({
                "frame": int(r["frame"]),
                "sim_t": float(r["sim_t"]),
                "x": float(r["x"]),
                "y": float(r["y"]),
                "z": float(r["z"]),
                "roll": float(r["roll"]),
                "pitch": float(r["pitch"]),
                "yaw": float(r["yaw"]),
                "vx": float(r["vx"]),
                "vy": float(r["vy"]),
                "wz": float(r["wz"]),
                "steer_fl": float(r["steer_fl"]),
                "steer_fr": float(r["steer_fr"]),
                "w_fl": float(r["w_fl"]),
                "w_fr": float(r["w_fr"]),
                "w_rl": float(r["w_rl"]),
                "w_rr": float(r["w_rr"]),
                "delta_cmd": float(r["delta_cmd"]),
                "v_cmd": float(r["v_cmd"]),
                "s_progress": float(r["s_progress"]),
                "d_active": float(r["d_active"]),
                "d_min_lidar": float(r["d_min_lidar"]),
                "phase": r["phase"],
            })
    return rows


def choose_camera(t: float, s: float, total_s: float, d_off: float):
    """动态多机位导演脚本：每个路段选用最具观赏性与工程可读性的视角。"""
    if s < 6.0:
        return "cam_overview", "Gazebo 3D · 公园全景俯视"
    elif s < 13.5:
        return "cam_chase", "Gazebo 3D · 随车跟拍视角"
    elif s < 23.0:
        return "cam_wheel", "Gazebo 3D · 前轮转向特写"
    elif s < 32.5:
        return "cam_scenic", "Gazebo 3D · 北侧花坛避障机位"
    elif s < 38.0:
        return "cam_chase", "Gazebo 3D · 随车跟拍视角"
    elif s < 46.5:
        return "cam_wheel", "Gazebo 3D · 弯道避障轮组特写"
    else:
        return "cam_overview", "Gazebo 3D · 公园全景俯视"


def render_map_card(
    width, height, map_state, scan_pts, local_path,
    traj_xy, loop_xy, cur_x, cur_y, cur_yaw, steer_fl, steer_fr,
):
    im = Image.new("RGB", (width, height), CARD)
    d = ImageDraw.Draw(im)
    d.rounded_rectangle((0, 0, width - 1, height - 1), radius=12, outline=BORDER, width=2)
    draw_text(d, (18, 24), "实时 2D 激光建图与避障路径", 20, WHITE, True)
    draw_text(d, (width - 18, 24), "/map · /scan", 15, CYAN, True, anchor="rm", mono=True)

    # Map viewport inside card
    mx0, my0, mw, mh = 16, 46, width - 32, height - 60
    # Preserve world aspect ratio (28 x 21 = 4:3)
    world_w = 2.0 * L.WORLD_HALF_X
    world_h = 2.0 * L.WORLD_HALF_Y
    scale = min(mw / world_w, mh / world_h)
    pw = int(round(world_w * scale))
    ph = int(round(world_h * scale))
    ox = mx0 + (mw - pw) // 2
    oy = my0 + (mh - ph) // 2

    def w2p(wx, wy):
        px = ox + (wx + L.WORLD_HALF_X) * scale
        py = oy + (L.WORLD_HALF_Y - wy) * scale
        return px, py

    # Render occupancy grid to RGB image (free=dark slate, occupied=crisp amber/white, unknown=deep navy)
    if map_state is not None:
        rgb_map = np.full((map_state.shape[0], map_state.shape[1], 3), (17, 27, 40), dtype=np.uint8)
        rgb_map[map_state == 1] = (36, 54, 74)       # free space
        rgb_map[map_state == 2] = (232, 240, 248)    # mapped obstacle
        # Flip Y because row 0 corresponds to -Y
        rgb_map = np.flipud(rgb_map)
        map_img = Image.fromarray(rgb_map, mode="RGB").resize((pw, ph), Image.NEAREST)
        im.paste(map_img, (ox, oy))
    else:
        d.rectangle((ox, oy, ox + pw, oy + ph), fill=(17, 27, 40))

    d.rectangle((ox, oy, ox + pw, oy + ph), outline=(58, 82, 108), width=1)

    # Planned global loop (dashed subtle grey-blue)
    pts_g = [w2p(x, y) for x, y in loop_xy[::3]]
    for k in range(0, len(pts_g) - 1, 2):
        d.line([pts_g[k], pts_g[k + 1]], fill=(96, 126, 156), width=2)

    # Draw 2 obstacle positions as crisp subtle warning markers (visual context)
    for _, obx, oby, _ in L.OBSTACLES:
        px, py = w2p(obx, oby)
        d.ellipse((px - 6, py - 6, px + 6, py + 6), outline=AMBER, width=2)

    # Driven trajectory (emerald/mint)
    if len(traj_xy) >= 2:
        pts_t = [w2p(x, y) for x, y in traj_xy]
        d.line(pts_t, fill=MINT, width=3)

    # Active local avoidance path (bright cyan)
    if local_path is not None and len(local_path) >= 2:
        pts_l = [w2p(float(p[0]), float(p[1])) for p in local_path]
        d.line(pts_l, fill=CYAN, width=4)

    # Live LiDAR returns (red dots)
    if scan_pts is not None and len(scan_pts) > 0:
        for p in scan_pts:
            px, py = w2p(float(p[0]), float(p[1]))
            if ox <= px < ox + pw and oy <= py < oy + ph:
                d.rectangle((px - 1.5, py - 1.5, px + 1.5, py + 1.5), fill=RED)

    # Draw oriented miniature 4-wheel car icon at (cur_x, cur_y, cur_yaw)
    cx, cy = w2p(cur_x, cur_y)
    c_y, s_y = math.cos(cur_yaw), math.sin(cur_yaw)

    def car_pt(lx, ly):
        wx = cur_x + lx * c_y - ly * s_y
        wy = cur_y + lx * s_y + ly * c_y
        return w2p(wx, wy)

    body_poly = [car_pt(0.45, 0.20), car_pt(0.45, -0.20), car_pt(-0.45, -0.20), car_pt(-0.45, 0.20)]
    d.polygon(body_poly, fill=(240, 245, 242), outline=EMERALD, width=2)
    # Direction arrow tip
    d.line([car_pt(0.0, 0.0), car_pt(0.62, 0.0)], fill=AMBER, width=2)
    # 4 mini wheels
    for lx, ly, st in [(0.28, 0.27, steer_fl), (0.28, -0.27, steer_fr), (-0.28, 0.27, 0.0), (-0.28, -0.27, 0.0)]:
        cs, ss = math.cos(st), math.sin(st)
        hw, hh = 0.14, 0.055
        w_pts = []
        for u, v in ((hw, hh), (hw, -hh), (-hw, -hh), (-hw, hh)):
            w_pts.append(car_pt(lx + u * cs - v * ss, ly + u * ss + v * cs))
        d.polygon(w_pts, fill=(255, 130, 42))

    return im


def render_telemetry_card(width, height, row, hist_rows):
    im = Image.new("RGB", (width, height), CARD)
    d = ImageDraw.Draw(im)
    d.rounded_rectangle((0, 0, width - 1, height - 1), radius=12, outline=BORDER, width=2)
    draw_text(d, (18, 24), "四轮阿克曼转向与运动遥测", 20, WHITE, True)
    draw_text(d, (width - 18, 24), "实时物理关节", 15, MINT, False, anchor="rm")

    # Left sub-area: Live top-down 4-wheel Ackermann chassis steering schematic
    cx, cy = 104, 130
    d.rounded_rectangle((16, 46, 192, height - 14), radius=8, fill=(14, 23, 34), outline=(42, 60, 80), width=1)
    # Body box
    d.rounded_rectangle((cx - 30, cy - 52, cx + 30, cy + 52), radius=10, fill=(38, 62, 58), outline=MINT, width=2)
    # Axles
    d.line([(cx - 46, cy - 34), (cx + 46, cy - 34)], fill=(120, 144, 168), width=3)
    d.line([(cx - 46, cy + 34), (cx + 46, cy + 34)], fill=(120, 144, 168), width=3)
    # Front arrow
    d.polygon([(cx, cy - 66), (cx - 8, cy - 54), (cx + 8, cy - 54)], fill=CYAN)

    # 4 wheels rotated by exact live joint steering angle (top = +X forward, left = +Y)
    wheels = [
        (cx - 46, cy - 34, row["steer_fl"], True),
        (cx + 46, cy - 34, row["steer_fr"], True),
        (cx - 46, cy + 34, 0.0, False),
        (cx + 46, cy + 34, 0.0, False),
    ]
    for wx, wy, ang, is_front in wheels:
        # In screen coords: up is -Y, right is +X; +ang (CCW left turn) rotates wheel top leftward
        ca, sa = math.cos(-ang), math.sin(-ang)
        hw, hh = 11, 22
        pts = []
        for u, v in ((-hw, -hh), (hw, -hh), (hw, hh), (-hw, hh)):
            pts.append((wx + u * ca - v * sa, wy + u * sa + v * ca))
        col = AMBER if (is_front and abs(ang) > 0.04) else (228, 128, 52) if is_front else (112, 134, 152)
        d.polygon(pts, fill=col, outline=WHITE, width=1)

    # Right sub-area: crisp KPI numbers + dual waveform (wider middle column for δL/δR)
    rx = 208
    rw = width - rx - 16
    kpis = [
        (0, "线速度 v", f"{row['vx']:.2f} m/s", MINT),
        (114, "前轮转角 δL/δR", f"{math.degrees(row['steer_fl']):+.1f}°/{math.degrees(row['steer_fr']):+.1f}°", AMBER),
        (286, "最近障碍净空", f"{min(row['d_min_lidar'], 9.99):.2f} m", CYAN if row["d_min_lidar"] > 0.7 else AMBER),
    ]
    for dx, lab, val, col in kpis:
        x0 = rx + dx
        draw_text(d, (x0, 56), lab, 14, MUTED, False)
        draw_text(d, (x0, 82), val, 16 if dx == 114 else 18, col, True, mono=True)

    # Dual scrolling waveform (last 8 seconds)
    gx0, gy0, gw, gh = rx, 106, rw, height - 134
    d.rounded_rectangle((gx0, gy0, gx0 + gw, gy0 + gh), radius=6, fill=(14, 23, 34), outline=(42, 60, 80), width=1)
    for frac in (0.25, 0.5, 0.75):
        yy = gy0 + int(gh * frac)
        d.line([(gx0 + 2, yy), (gx0 + gw - 2, yy)], fill=(32, 46, 64), width=1)

    if len(hist_rows) >= 2:
        t_now = row["sim_t"]
        t_win = 8.0
        pts_v = []
        pts_d = []
        for hr in hist_rows:
            u = 1.0 + (hr["sim_t"] - t_now) / t_win
            if 0.0 <= u <= 1.0:
                px = gx0 + 4 + u * (gw - 8)
                # v in [0, 1.4] m/s -> bottom to top
                pv_y = gy0 + gh - 8 - (max(0.0, min(1.4, hr["vx"])) / 1.4) * (gh - 16)
                # delta in [-30, +30] deg -> centered
                deg = math.degrees(hr["steer_fl"])
                pd_y = gy0 + gh / 2 - (max(-30.0, min(30.0, deg)) / 30.0) * (gh * 0.42)
                pts_v.append((px, pv_y))
                pts_d.append((px, pd_y))
        if len(pts_v) >= 2:
            d.line(pts_v, fill=MINT, width=2)
        if len(pts_d) >= 2:
            d.line(pts_d, fill=AMBER, width=2)

    draw_text(d, (gx0 + 4, height - 18), "━ 速度 v(t)   ━ 前轮转角 δL(t)", 13, MUTED, False)
    draw_text(d, (gx0 + gw - 4, height - 18), "最近 8 s", 13, MUTED, False, anchor="rm")
    return im


def load_cam_img(run_dir: Path, cam: str, idx: int) -> Image.Image:
    p = run_dir / "frames" / cam / f"{idx:05d}.jpg"
    with Image.open(p) as im:
        return im.convert("RGB")


def compose_video(run_dir: Path, out_mp4: Path):
    rows = load_telemetry(run_dir)
    if not rows:
        raise RuntimeError(f"No telemetry in {run_dir}")
    total_s = L.sample_loop(ds=0.10)[-1][4]
    loop_xy = np.array([(p[0], p[1]) for p in L.sample_loop(ds=0.10)], dtype=np.float64)

    scans_npz = np.load(run_dir / "scans.npz")
    paths_npz = np.load(run_dir / "local_paths.npz")
    maps_npz = np.load(run_dir / "maps.npz")

    out_mp4.parent.mkdir(parents=True, exist_ok=True)
    cmd = [
        "ffmpeg", "-y",
        "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", "1920x1080", "-r", "25", "-i", "-",
        "-c:v", "libx264", "-preset", "medium", "-crf", "19",
        "-pix_fmt", "yuv420p", "-movflags", "+faststart",
        str(out_mp4),
    ]
    proc = subprocess.Popen(cmd, stdin=subprocess.PIPE, stderr=subprocess.DEVNULL)

    def write_frame(im: Image.Image):
        proc.stdin.write(np.asarray(im, dtype=np.uint8).tobytes())

    # ------------------------------------------------------------------
    # Segment 1: Blender Cycles OptiX GPU hero intro (112 frames = 4.48 s)
    # ------------------------------------------------------------------
    hero_dir = L.MEDIA / "hero_frames"
    hero_files = sorted(hero_dir.glob("f*.jpg"))
    last_hero = None
    if hero_files:
        print(f"Encoding {len(hero_files)} Blender Cycles hero intro frames...", flush=True)
        for i, hf in enumerate(hero_files):
            with Image.open(hf) as raw:
                fr = raw.convert("RGB").resize((1920, 1080), Image.BICUBIC)
            overlay = Image.new("RGBA", (1920, 1080), (0, 0, 0, 0))
            od = ImageDraw.Draw(overlay)
            # Clean dark-glass lower-third title bar
            alpha = int(200 * min(1.0, (i + 1) / 14.0))
            od.rectangle((0, 910, 1920, 1080), fill=(12, 22, 34, alpha))
            od.rectangle((0, 910, 1920, 914), fill=(78, 232, 192, alpha))
            od.text((72, 962), "PK-03 公园四轮阿克曼无人巡游车仿真系统", font=get_font(44, True), fill=(248, 250, 252, int(255 * min(1.0, (i + 1) / 14.0))), anchor="lm")
            od.text((74, 1024), "ROS 2 Humble  ·  Gazebo 11  ·  四轮独立物理滚转与阿克曼转向  ·  2D 激光建图与动态避障", font=get_font(24, False), fill=(198, 222, 232, int(255 * min(1.0, (i + 1) / 16.0))), anchor="lm")
            od.text((1848, 992), "翠湖生态公园", font=get_font(28, True), fill=(255, 196, 98, int(255 * min(1.0, (i + 1) / 16.0))), anchor="rm")
            out_fr = Image.alpha_composite(fr.convert("RGBA"), overlay).convert("RGB")
            last_hero = out_fr
            write_frame(out_fr)

    # ------------------------------------------------------------------
    # Segment 2: Full live ROS 2 + Gazebo 11 multi-camera dashboard
    # ------------------------------------------------------------------
    print(f"Encoding {len(rows)} Gazebo live dashboard frames...", flush=True)
    cur_map = None
    traj_xy = []
    prev_cam = None
    fade_left = 0
    fade_src = None
    last_main = None
    crossfade_hero = 10

    for i, r in enumerate(rows):
        idx = r["frame"]
        traj_xy.append((r["x"], r["y"]))
        m_key = f"m{idx:05d}"
        if m_key in maps_npz:
            cur_map = maps_npz[m_key]
        scan_pts = scans_npz[f"s{idx:05d}"] if f"s{idx:05d}" in scans_npz else None
        local_path = paths_npz[f"p{idx:05d}"] if f"p{idx:05d}" in paths_npz else None

        cam_name, cam_label = choose_camera(r["sim_t"], r["s_progress"], total_s, r["d_active"])
        main_img = load_cam_img(run_dir, cam_name, idx)

        if prev_cam is not None and cam_name != prev_cam:
            fade_src = last_main
            fade_left = 6
        if fade_left > 0 and fade_src is not None:
            alpha = (7 - fade_left) / 7.0
            main_disp = Image.blend(fade_src, main_img, alpha)
            fade_left -= 1
        else:
            main_disp = main_img
        last_main = main_img
        prev_cam = cam_name

        # Build 1920x1080 dashboard frame
        canvas = Image.new("RGB", (1920, 1080), BG)
        d = ImageDraw.Draw(canvas)

        # Header bar
        d.rectangle((0, 0, 1920, 74), fill=(18, 29, 42))
        d.line([(0, 74), (1920, 74)], fill=BORDER, width=2)
        draw_text(d, (28, 37), "PK-03 公园四轮无人巡游车仿真", 28, WHITE, True)
        pct = min(100, int(round(100.0 * r["s_progress"] / total_s)))
        # Center status pill
        phase = r["phase"]
        pill_col = AMBER if "避障" in phase else CYAN if "弯道" in phase else MINT
        d.rounded_rectangle((780, 16, 1140, 58), radius=21, fill=(28, 44, 62), outline=pill_col, width=2)
        d.ellipse((802, 29, 818, 45), fill=pill_col)
        draw_text(d, (972, 37), phase, 22, pill_col, True, anchor="mm")
        draw_text(d, (1892, 37), f"仿真时间 {r['sim_t']:5.1f} s   |   进度 {pct:3d}%", 22, WHITE, True, anchor="rm")

        # Main 3D Gazebo viewport (1240×860 @ x=24, y=86)
        canvas.paste(main_disp, (24, 86))
        d.rounded_rectangle((24, 86, 1264, 946), radius=10, outline=BORDER, width=2)
        # Camera badge pill inside main viewport (top-left, wide enough so no edge clipping)
        cam_ov = Image.new("RGBA", (320, 40), (14, 23, 34, 190))
        cd = ImageDraw.Draw(cam_ov)
        cd.rounded_rectangle((0, 0, 319, 39), radius=8, outline=(78, 232, 192, 145), width=1)
        cd.text((160, 20), cam_label, font=get_font(18, True), fill=(242, 246, 252, 255), anchor="mm")
        canvas.paste(cam_ov, (42, 102), cam_ov)

        # Right Panel: Map Card (616×350 @ x=1280, y=86)
        map_card = render_map_card(
            616, 350, cur_map, scan_pts, local_path,
            traj_xy, loop_xy, r["x"], r["y"], r["yaw"], r["steer_fl"], r["steer_fr"],
        )
        canvas.paste(map_card, (1280, 86))

        # Right Panel: Onboard Front Camera Card (616×264 @ x=1280, y=448)
        d.rounded_rectangle((1280, 448, 1896, 712), radius=12, fill=CARD, outline=BORDER, width=2)
        draw_text(d, (1298, 470), "车载前视相机", 20, WHITE, True)
        draw_text(d, (1878, 470), "/cam_onboard", 15, CYAN, True, anchor="rm", mono=True)
        onb = load_cam_img(run_dir, "cam_onboard", idx)
        canvas.paste(onb, (1292, 488))
        if "避障" in phase:
            d.rounded_rectangle((1292, 488, 1884, 712), radius=0, outline=AMBER, width=3)
            warn = Image.new("RGBA", (220, 32), (255, 168, 48, 220))
            wd = ImageDraw.Draw(warn)
            wd.text((110, 16), "▲ 检测前方养护路障", font=get_font(16, True), fill=(18, 24, 30, 255), anchor="mm")
            canvas.paste(warn, (1656, 496), warn)

        # Right Panel: Ackermann Steering & Telemetry Card (616×222 @ x=1280, y=724)
        hist = rows[max(0, i - 205):i + 1]
        tel_card = render_telemetry_card(616, 222, r, hist)
        canvas.paste(tel_card, (1280, 724))

        # Bottom Status Bar (1920×112 @ y=968 -> compact crisp footer)
        d.rectangle((0, 962, 1920, 1080), fill=(18, 29, 42))
        d.line([(0, 962), (1920, 962)], fill=BORDER, width=2)
        draw_text(d, (28, 996), "四轮角速度 (/joint_states)", 18, MUTED, True)
        ws = f"FL {r['w_fl']:4.1f}   FR {r['w_fr']:4.1f}   RL {r['w_rl']:4.1f}   RR {r['w_rr']:4.1f}  rad/s"
        draw_text(d, (274, 996), ws, 20, MINT, True, mono=True)
        cmd_s = f"指令:  v = {r['v_cmd']:.2f} m/s   |   δ = {math.degrees(r['delta_cmd']):+.1f}°   |   横向偏移 = {r['d_active']:+.2f} m"
        draw_text(d, (28, 1038), cmd_s, 20, WHITE, False)

        # Map Legend on right side of bottom bar
        draw_text(d, (1292, 996), "━ 已行轨迹   ", 18, MINT, False, anchor="lm")
        draw_text(d, (1422, 996), "━ 避障路径   ", 18, CYAN, False, anchor="lm")
        draw_text(d, (1552, 996), "■ 建图障碍   ", 18, WHITE, False, anchor="lm")
        draw_text(d, (1682, 996), "● 实时激光点云", 18, RED, False, anchor="lm")
        draw_text(d, (1892, 1038), f"里程 {r['s_progress']:4.1f} / {total_s:.1f} m   ·   车身姿态 Roll {math.degrees(r['roll']):+.1f}°  Pitch {math.degrees(r['pitch']):+.1f}°", 18, CYAN, False, anchor="rm")

        if i < crossfade_hero and last_hero is not None:
            a = (i + 1) / (crossfade_hero + 1)
            canvas = Image.blend(last_hero, canvas, a)

        write_frame(canvas)
        if i % 250 == 0:
            print(f"  encoded {i}/{len(rows)} frames...", flush=True)

    proc.stdin.close()
    rc = proc.wait()
    if rc != 0:
        raise RuntimeError(f"ffmpeg failed with exit code {rc}")
    print(f"SUCCESS: wrote {out_mp4} ({out_mp4.stat().st_size / 1e6:.2f} MB)", flush=True)


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("--run", required=True)
    p.add_argument("--out", default=str(L.ROOT / "公园无人巡游车演示视频.mp4"))
    args = p.parse_args()
    compose_video(Path(args.run), Path(args.out))
