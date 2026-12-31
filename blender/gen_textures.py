"""生成公园地面贴图（草坪、石板步道、路缘石、树影AO）、木纹、树皮与指示牌贴图。"""
import math
import sys
from pathlib import Path
import numpy as np
from PIL import Image, ImageDraw, ImageFilter, ImageFont

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
from park_patrol import layout as L

TEX = L.TEXTURES
TEX.mkdir(parents=True, exist_ok=True)


def font_cjk(size, bold=True):
    name = "NotoSansCJK-Bold.ttc" if bold else "NotoSansCJK-Regular.ttc"
    return ImageFont.truetype(f"/usr/share/fonts/opentype/noto/{name}", size, index=2)


def make_park_ground():
    W, H = 2048, 2048
    xs = np.linspace(-L.WORLD_HALF_X, L.WORLD_HALF_X, W, dtype=np.float32)
    ys = np.linspace(L.WORLD_HALF_Y, -L.WORLD_HALF_Y, H, dtype=np.float32)  # top row = +Y
    X, Y = np.meshgrid(xs, ys)

    rng = np.random.default_rng(42)

    # 1) 多层阳光草坪基底（温暖草绿 + 柔和大尺度色斑 + 细草纹）
    macro = (
        np.sin(X * 0.48 + 0.5) * np.cos(Y * 0.52 - 0.3) * 0.5
        + np.sin(X * 0.21 - Y * 0.29) * 0.5
    )
    stripe = np.sin((X + Y * 0.25) * 3.1) * 0.04  # 隐约修剪草坪条纹
    speckle = rng.normal(0.0, 0.028, (H, W)).astype(np.float32)

    grass_r = np.clip(92 + macro * 16 + stripe * 90 + speckle * 255, 58, 138)
    grass_g = np.clip(149 + macro * 21 + stripe * 110 + speckle * 255, 108, 188)
    grass_b = np.clip(72 + macro * 10 + stripe * 50 + speckle * 190, 48, 104)

    img = np.stack([grass_r, grass_g, grass_b], axis=-1)

    # 2) 计算环形步道、中央广场、十字连廊距离场
    cx = np.clip(X, -L.LOOP_HALF_STRAIGHT, L.LOOP_HALF_STRAIGHT)
    d_loop = np.abs(np.hypot(X - cx, Y) - L.LOOP_RADIUS)
    d_plaza = np.hypot(X, Y)
    in_cross_x = (np.abs(Y) < L.CROSSWALK_WIDTH / 2) & (np.abs(X) < 4.2)
    in_cross_y = (np.abs(X) < L.CROSSWALK_WIDTH / 2) & (np.abs(Y) < L.LOOP_RADIUS - 1.2)

    on_loop = d_loop <= L.HALF_PATH_W
    on_plaza = d_plaza <= L.PLAZA_RADIUS
    on_pave = on_loop | on_plaza | in_cross_x | in_cross_y

    # 石板拼接砖纹理（暖米黄/浅砂岩，接缝清晰自然）
    tile_x = np.floor(X * 2.5)
    tile_y = np.floor(Y * 2.5)
    fx = (X * 2.5) % 1.0
    fy = (Y * 2.5) % 1.0
    row_shift = (tile_y % 2) * 0.5
    fx_s = (X * 2.5 + row_shift) % 1.0
    grout = (fx_s < 0.045) | (fx_s > 0.955) | (fy < 0.045) | (fy > 0.955)
    tile_hash = np.sin(tile_x * 12.9898 + tile_y * 78.233 + row_shift * 19.1) * 43758.5453
    tile_var = (tile_hash - np.floor(tile_hash)) - 0.5
    stone_noise = rng.normal(0.0, 0.018, (H, W)).astype(np.float32)

    pave_r = np.clip(192 + tile_var * 22 + stone_noise * 200, 152, 214)
    pave_g = np.clip(179 + tile_var * 20 + stone_noise * 190, 142, 200)
    pave_b = np.clip(154 + tile_var * 16 + stone_noise * 170, 120, 178)

    # 砖缝加深
    pave_r = np.where(grout, pave_r * 0.74, pave_r)
    pave_g = np.where(grout, pave_g * 0.73, pave_g)
    pave_b = np.where(grout, pave_b * 0.71, pave_b)

    # 步道中心虚线导引条（淡灰白景观砖线，增强巡游路线可读性）
    in_loop_straight = np.abs(X) < L.LOOP_HALF_STRAIGHT
    arc_ang = np.arctan2(Y, X - cx)
    s_param = np.where(in_loop_straight, X, arc_ang * L.LOOP_RADIUS)
    is_dash = (np.abs(d_loop) < 0.045) & (((s_param * 1.1) % 1.0) < 0.52)
    pave_r = np.where(is_dash, 242, pave_r)
    pave_g = np.where(is_dash, 238, pave_g)
    pave_b = np.where(is_dash, 224, pave_b)

    # 路缘石镶边（浅灰花岗岩，宽度 0.14 m）
    curb_loop = (d_loop >= L.HALF_PATH_W - 0.14) & (d_loop <= L.HALF_PATH_W + 0.06)
    curb_plaza = (d_plaza >= L.PLAZA_RADIUS - 0.14) & (d_plaza <= L.PLAZA_RADIUS + 0.06) & (~on_loop)
    on_curb = curb_loop | curb_plaza

    img[on_pave, 0] = pave_r[on_pave]
    img[on_pave, 1] = pave_g[on_pave]
    img[on_pave, 2] = pave_b[on_pave]

    curb_c = np.clip(182 + stone_noise * 180, 150, 206)
    img[on_curb, 0] = curb_c[on_curb]
    img[on_curb, 1] = curb_c[on_curb] * 0.99
    img[on_curb, 2] = curb_c[on_curb] * 0.95

    # 中央圆花坛广场同心装饰石环
    ring1 = (d_plaza >= 2.20) & (d_plaza <= 2.38)
    ring2 = (d_plaza >= 3.00) & (d_plaza <= 3.16)
    ring_m = ring1 | ring2
    img[ring_m, 0] = 178
    img[ring_m, 1] = 166
    img[ring_m, 2] = 148

    # 3) 烘焙柔和 AO 阴影（树、长椅、花坛、路灯、拱门柱）
    pil = Image.fromarray(img.astype(np.uint8), mode="RGB")
    shadow = Image.new("RGBA", (W, H), (0, 0, 0, 0))
    sd = ImageDraw.Draw(shadow)

    def to_px(wx, wy):
        u = (wx + L.WORLD_HALF_X) / (2 * L.WORLD_HALF_X) * W
        v = (L.WORLD_HALF_Y - wy) / (2 * L.WORLD_HALF_Y) * H
        return u, v

    def rx(m):
        return m / (2 * L.WORLD_HALF_X) * W

    def ry(m):
        return m / (2 * L.WORLD_HALF_Y) * H

    # 太阳方向 (-0.35, 0.25, -0.88)，影子略微朝 (+0.45, -0.32) 偏移
    for tx, ty, sp, sc, _ in L.TREES:
        u, v = to_px(tx + 0.55 * sc, ty - 0.35 * sc)
        rad = (1.15 if sp == "pine" else 1.55) * sc
        sd.ellipse((u - rx(rad), v - ry(rad), u + rx(rad), v + ry(rad)), fill=(16, 28, 16, 62))
    # 中央花坛
    u, v = to_px(0.2, -0.15)
    sd.ellipse((u - rx(2.2), v - ry(2.2), u + rx(2.2), v + ry(2.2)), fill=(20, 26, 18, 56))
    # 长椅
    for bx, by, _ in L.BENCHES:
        u, v = to_px(bx + 0.1, by - 0.08)
        sd.ellipse((u - rx(0.85), v - ry(0.45), u + rx(0.85), v + ry(0.45)), fill=(18, 22, 18, 50))
    # 长条花坛
    for fx, fy, _ in L.FLOWERBED_STRIPS:
        u, v = to_px(fx + 0.08, fy - 0.06)
        sd.rounded_rectangle((u - rx(1.18), v - ry(0.50), u + rx(1.18), v + ry(0.50)), radius=12, fill=(18, 26, 18, 46))
    for fx, fy in L.FLOWER_CLUSTERS:
        u, v = to_px(fx + 0.08, fy - 0.06)
        sd.ellipse((u - rx(0.86), v - ry(0.86), u + rx(0.86), v + ry(0.86)), fill=(18, 26, 18, 46))

    shadow = shadow.filter(ImageFilter.GaussianBlur(radius=10))
    out = Image.alpha_composite(pil.convert("RGBA"), shadow).convert("RGB")

    # 起点微弱白色泊车框标志（方便观众一眼看清起终点）
    od = ImageDraw.Draw(out)
    u0, v0 = to_px(L.START_X, L.START_Y)
    od.rectangle((u0 - rx(0.62), v0 - ry(0.46), u0 + rx(0.62), v0 + ry(0.46)), outline=(245, 245, 238), width=4)

    out.save(TEX / "park_ground.png", optimize=True)
    print("Saved park_ground.png")


def make_wood_slat():
    W, H = 512, 512
    rng = np.random.default_rng(7)
    y = np.linspace(0, 1, H)[:, None]
    x = np.linspace(0, 1, W)[None, :]
    grain = np.sin((x * 16 + np.sin(y * 7.5) * 0.35) * math.pi) * 0.5 + 0.5
    fine = np.sin(x * 120 + y * 4) * 0.08 + rng.normal(0, 0.025, (H, W))
    r = np.clip(174 + (grain - 0.5) * 34 + fine * 65, 118, 212)
    g = np.clip(116 + (grain - 0.5) * 26 + fine * 50, 76, 154)
    b = np.clip(62 + (grain - 0.5) * 18 + fine * 35, 38, 92)
    Image.fromarray(np.stack([r, g, b], axis=-1).astype(np.uint8)).save(TEX / "wood_slat.png")
    print("Saved wood_slat.png")


def make_bark():
    W, H = 512, 512
    rng = np.random.default_rng(13)
    y = np.linspace(0, 1, H)[:, None]
    x = np.linspace(0, 1, W)[None, :]
    furrow = np.sin(x * 68 + np.sin(y * 18) * 1.1) * 0.5 + 0.5
    n = rng.normal(0, 0.06, (H, W))
    r = np.clip(98 + (furrow - 0.5) * 42 + n * 95, 48, 145)
    g = np.clip(72 + (furrow - 0.5) * 32 + n * 80, 34, 112)
    b = np.clip(50 + (furrow - 0.5) * 24 + n * 65, 22, 82)
    Image.fromarray(np.stack([r, g, b], axis=-1).astype(np.uint8)).save(TEX / "bark.png")
    print("Saved bark.png")


def make_sign_park():
    W, H = 1024, 256
    im = Image.new("RGB", (W, H), (24, 88, 62))
    d = ImageDraw.Draw(im)
    d.rounded_rectangle((12, 12, W - 12, H - 12), radius=18, outline=(235, 206, 134), width=6)
    d.rounded_rectangle((24, 24, W - 24, H - 24), radius=12, outline=(196, 226, 204), width=2)
    f1 = font_cjk(64, True)
    f2 = font_cjk(34, False)
    t1 = "翠湖生态公园"
    t2 = "PK-03 无人巡游车示范区"
    b1 = d.textbbox((0, 0), t1, font=f1)
    b2 = d.textbbox((0, 0), t2, font=f2)
    d.text(((W - (b1[2] - b1[0])) // 2, 42), t1, fill=(252, 247, 228), font=f1)
    d.text(((W - (b2[2] - b2[0])) // 2, 152), t2, fill=(235, 206, 134), font=f2)
    im.save(TEX / "sign_park.png")
    print("Saved sign_park.png")


def make_sign_caution():
    W, H = 512, 192
    im = Image.new("RGB", (W, H), (246, 194, 34))
    d = ImageDraw.Draw(im)
    for k in range(-4, 18):
        x = k * 48
        d.polygon([(x, 0), (x + 22, 0), (x - 16, 40), (x - 38, 40)], fill=(28, 30, 32))
        d.polygon([(x, H - 40), (x + 22, H - 40), (x - 16, H), (x - 38, H)], fill=(28, 30, 32))
    f = font_cjk(46, True)
    txt = "前方养护 · 请绕行"
    b = d.textbbox((0, 0), txt, font=f)
    d.text(((W - (b[2] - b[0])) // 2, (H - (b[3] - b[1])) // 2 - 4), txt, fill=(22, 24, 26), font=f)
    im.save(TEX / "sign_caution.png")
    print("Saved sign_caution.png")


def make_car_badge():
    W, H = 512, 128
    im = Image.new("RGB", (W, H), (22, 104, 78))
    d = ImageDraw.Draw(im)
    d.rectangle((0, 0, 18, H), fill=(240, 128, 36))
    d.rectangle((W - 18, 0, W, H), fill=(240, 128, 36))
    f1 = font_cjk(56, True)
    f2 = font_cjk(26, True)
    d.text((38, 16), "PK-03", fill=(250, 250, 246), font=f1)
    d.text((232, 36), "PARK ROVER", fill=(238, 212, 134), font=f2)
    im.save(TEX / "car_badge.png")
    print("Saved car_badge.png")


if __name__ == "__main__":
    L.verify_clearances()
    make_park_ground()
    make_wood_slat()
    make_bark()
    make_sign_park()
    make_sign_caution()
    make_car_badge()
    print("All textures generated successfully.")
