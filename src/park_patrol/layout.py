"""PK-03 公园四轮阿克曼无人巡游车仿真 - 单一坐标与布局真值源。"""
from pathlib import Path
import math

ROOT = Path(__file__).resolve().parents[2]
ASSETS = ROOT / "assets"
MESHES = ASSETS / "meshes"
TEXTURES = MESHES / "textures"
BLENDER_DIR = ROOT / "blender"
MEDIA = ROOT / "media"
RUNS = ROOT / "runs"

# 公园世界范围 (m): 28 m × 21 m（足够容纳弯道外侧树木、长椅与花坛并保持步道畅通）
WORLD_HALF_X = 14.0
WORLD_HALF_Y = 10.5
FENCE_X = 13.4
FENCE_Y = 9.9

# 环形观光步道（圆角跑道形 Stadium Loop）
LOOP_HALF_STRAIGHT = 5.2   # 直道 x ∈ [-5.2, +5.2]
LOOP_RADIUS = 5.2          # 半圆弯道圆心 (±5.2, 0), 半径 5.2 m
PATH_WIDTH = 3.2           # 步道全宽 3.2 m (内沿 -1.6 m, 外沿 +1.6 m)
HALF_PATH_W = PATH_WIDTH / 2.0

# 中央圆形花坛广场
PLAZA_RADIUS = 3.6
CENTRAL_BED_RADIUS = 1.95
CROSSWALK_WIDTH = 1.6

# 车辆参数（与 plugins/park_ackermann.cpp、build_assets.py 严格一致）
WHEELBASE = 0.56
TRACK_WIDTH = 0.54
WHEEL_RADIUS = 0.135
WHEEL_WIDTH = 0.095
MAX_STEER = 0.48
HALF_CAR_W = 0.32          # 含轮外沿半宽

# 车辆起点：南侧花坛大道西端，面朝东 (+X)，刚穿过公园入口拱门
START_X = -4.8
START_Y = -5.2
START_YAW = 0.0

# 12 把公园长椅: (x, y, yaw_rad) —— 正面朝 +Y 的局域模型旋转 yaw 后朝向目标方向
BENCHES = [
    # 南侧外沿（朝北 +Y 看向步道与中央花坛）
    (-2.8, -7.25, 0.0),
    (0.4, -7.25, 0.0),
    (3.6, -7.25, 0.0),
    # 北侧外沿（朝南 -Y 看向步道）
    (-3.0, 7.25, math.pi),
    (0.8, 7.25, math.pi),
    (3.8, 7.25, math.pi),
    # 东弯外沿（距圆心(5.2,0) 半径 7.35 m，严格在 6.8 m 路缘之外）
    (5.2 + 7.35 * math.cos(-0.42), 7.35 * math.sin(-0.42), -0.42 + math.pi / 2),
    (5.2 + 7.35 * math.cos(0.42), 7.35 * math.sin(0.42), 0.42 + math.pi / 2),
    # 西弯外沿（距圆心(-5.2,0) 半径 7.35 m）
    (-5.2 - 7.35 * math.cos(-0.42), 7.35 * math.sin(-0.42), -(-0.42) - math.pi / 2),
    (-5.2 - 7.35 * math.cos(0.42), 7.35 * math.sin(0.42), -0.42 - math.pi / 2),
    # 中央广场两把长椅（朝向中心圆花坛 (0, 0)）
    (-2.55, 1.55, math.atan2(-1.55, 2.55) - math.pi / 2),
    (2.55, -1.55, math.atan2(1.55, -2.55) - math.pi / 2),
]

# 8 座沿路长条花坛 (2.2 m × 0.85 m): (x, y, yaw)
FLOWERBED_STRIPS = [
    # 南侧内沿 & 外沿
    (-2.4, -3.05, 0.0),
    (2.4, -3.05, 0.0),
    (-1.2, -7.25, 0.0),
    (2.0, -7.25, 0.0),
    # 北侧内沿 & 外沿
    (-2.4, 3.05, 0.0),
    (2.4, 3.05, 0.0),
    (-1.1, 7.25, 0.0),
    (2.3, 7.25, 0.0),
]

# 8 组圆形花丛 (R = 0.78 m): 严格避开 3.2 m 步道 (dist >= 2.38 m)
FLOWER_CLUSTERS = [
    (4.75, -2.35),    # 东弯内侧南
    (4.75, 2.35),     # 东弯内侧北
    (-4.75, 2.35),    # 西弯内侧北
    (-4.75, -2.35),   # 西弯内侧南
    (11.6, -5.8),     # 东南草坪角
    (11.6, 5.8),      # 东北草坪角
    (-11.6, 5.8),     # 西北草坪角
    (-11.6, -5.8),    # 西南草坪角
]

# 18 棵公园树木: (x, y, species, scale, yaw)
# species ∈ {"oak", "blossom", "pine"}
# 南侧中央 x∈[-4.0, +4.0], y<-7.5 保持开阔，保证 cam_overview 俯视视野无遮挡！
TREES = [
    # 内侧草坪 4 棵景观树（樱花 + 橡树）
    (4.85, -1.15, "blossom", 0.96, 0.4),
    (4.85, 1.15, "oak", 0.95, 1.9),
    (-4.85, 1.15, "blossom", 0.92, 2.7),
    (-4.85, -1.15, "oak", 0.94, 0.9),
    # 北侧林荫背景树排（丰富远景层次）
    (-9.2, 8.6, "pine", 1.05, 0.3),
    (-5.6, 8.65, "oak", 1.08, 1.2),
    (-2.2, 8.7, "blossom", 1.02, 2.1),
    (1.4, 8.7, "oak", 1.06, 0.7),
    (5.2, 8.65, "blossom", 1.04, 1.5),
    (9.0, 8.6, "pine", 1.10, 2.9),
    # 东侧树林（圆心(5.2,0)外半径 >= 7.6 m）
    (11.8, -4.6, "oak", 0.98, 0.5),
    (12.85, 0.0, "blossom", 1.04, 1.4),
    (11.8, 4.6, "pine", 1.02, 2.2),
    # 西侧树林（圆心(-5.2,0)外半径 >= 7.6 m）
    (-11.8, 4.6, "oak", 0.98, 1.1),
    (-12.85, 0.0, "pine", 1.02, 2.5),
    (-11.8, -4.6, "blossom", 0.95, 0.8),
    # 南侧两端树（中间留出俯视通道）
    (-9.2, -8.3, "oak", 0.92, 1.7),
    (9.2, -8.3, "blossom", 0.96, 0.6),
]

# 8 盏公园复古路灯: (x, y)
LAMPS = [
    (-5.0, -7.12),
    (5.0, -7.12),
    (-5.0, 7.12),
    (5.0, 7.12),
    (5.2 + 7.10 * math.cos(-0.85), 7.10 * math.sin(-0.85)),
    (5.2 + 7.10 * math.cos(0.85), 7.10 * math.sin(0.85)),
    (-5.2 - 7.10 * math.cos(0.85), 7.10 * math.sin(0.85)),
    (-5.2 - 7.10 * math.cos(-0.85), 7.10 * math.sin(-0.85)),
]

# 公园入口木质拱门（横跨南侧西端步道 x = -5.45，两立柱 y = -7.05 / -3.35，净空 3.4m）
ARCH_POS = (-5.55, -5.2, 0.0)

# 2 处临时公园养护锥桶路障: (name, x, y, yaw)
# yaw 使路障横栏 (局部 X=0.44m, Y=0.84m) 垂直于行驶方向
# 障碍 1：北直道外半侧 (x=0.6, y=5.68)，车辆向东往西行驶，内侧留出 1.65 m 净空绕行通道 (y∈[3.60, 5.26])
# 障碍 2：西弯顶点外半侧 (x=-10.85, y=0.0)，距圆心(-5.2,0) 5.65 m，内侧留出 1.65 m 净空通道 (R∈[3.60, 5.23])
OBSTACLES = [
    ("roadblock_north", 0.6, 5.68, 0.0),
    ("roadblock_west", -10.85, 0.0, math.pi / 2),
]


def dist_to_loop_centerline(x: float, y: float) -> float:
    """点 (x, y) 到环形步道中心线的最短距离（有符号无意义，这里返回非负距离）。"""
    cx = max(-LOOP_HALF_STRAIGHT, min(LOOP_HALF_STRAIGHT, x))
    return abs(math.hypot(x - cx, y) - LOOP_RADIUS)


def sample_loop(ds: float = 0.10):
    """按弧长 ds 等距采样闭环路径，起点在南直道 (START_X, START_Y)，逆时针方向。
    返回 list of (x, y, tx, ty, s, is_curve)。
    """
    pts = []
    # 1) 南直道: x from START_X to +5.2, y = -5.2
    n_s1 = int(round((LOOP_HALF_STRAIGHT - START_X) / ds))
    for i in range(n_s1):
        x = START_X + i * ds
        pts.append((x, -LOOP_RADIUS, 1.0, 0.0, False))
    # 2) 东半圆: angle from -pi/2 to +pi/2 around (+5.2, 0)
    arc_len = math.pi * LOOP_RADIUS
    n_e = int(round(arc_len / ds))
    for i in range(n_e):
        a = -math.pi / 2 + (i / n_e) * math.pi
        pts.append((
            LOOP_HALF_STRAIGHT + LOOP_RADIUS * math.cos(a),
            LOOP_RADIUS * math.sin(a),
            -math.sin(a),
            math.cos(a),
            True,
        ))
    # 3) 北直道: x from +5.2 to -5.2, y = +5.2
    n_n = int(round((2 * LOOP_HALF_STRAIGHT) / ds))
    for i in range(n_n):
        x = LOOP_HALF_STRAIGHT - i * ds
        pts.append((x, LOOP_RADIUS, -1.0, 0.0, False))
    # 4) 西半圆: angle from +pi/2 to +3*pi/2 around (-5.2, 0)
    n_w = int(round(arc_len / ds))
    for i in range(n_w):
        a = math.pi / 2 + (i / n_w) * math.pi
        pts.append((
            -LOOP_HALF_STRAIGHT + LOOP_RADIUS * math.cos(a),
            LOOP_RADIUS * math.sin(a),
            -math.sin(a),
            math.cos(a),
            True,
        ))
    # 5) 南直道西段回到起点: x from -5.2 to START_X
    n_s2 = int(round((START_X - (-LOOP_HALF_STRAIGHT)) / ds))
    for i in range(n_s2):
        x = -LOOP_HALF_STRAIGHT + i * ds
        pts.append((x, -LOOP_RADIUS, 1.0, 0.0, False))

    out = []
    s = 0.0
    for i, (x, y, tx, ty, is_c) in enumerate(pts):
        if i > 0:
            px, py = pts[i - 1][0], pts[i - 1][1]
            s += math.hypot(x - px, y - py)
        out.append((x, y, tx, ty, s, is_c))
    # Append exact closure point
    px, py = pts[-1][0], pts[-1][1]
    s += math.hypot(START_X - px, START_Y - py)
    out.append((START_X, START_Y, 1.0, 0.0, s, False))
    return out


def verify_clearances():
    """检查所有静态公园设施是否严格位于 3.2m 步道之外。"""
    issues = []
    for i, (x, y, _) in enumerate(BENCHES):
        d = dist_to_loop_centerline(x, y)
        if d < HALF_PATH_W + 0.30:
            issues.append(f"Bench {i} at ({x:.2f},{y:.2f}) too close to path: d={d:.2f}")
    for i, (x, y, _, _, _) in enumerate(TREES):
        d = dist_to_loop_centerline(x, y)
        if d < HALF_PATH_W + 0.35:
            issues.append(f"Tree {i} at ({x:.2f},{y:.2f}) too close to path: d={d:.2f}")
    for i, (x, y, _) in enumerate(FLOWERBED_STRIPS):
        d = dist_to_loop_centerline(x, y)
        if d < HALF_PATH_W + 0.42:
            issues.append(f"Flowerbed strip {i} at ({x:.2f},{y:.2f}) too close to path: d={d:.2f}")
    for i, (x, y) in enumerate(FLOWER_CLUSTERS):
        d = dist_to_loop_centerline(x, y)
        if d < HALF_PATH_W + 0.78:
            issues.append(f"Flower cluster {i} at ({x:.2f},{y:.2f}) too close to path: d={d:.2f}")
    for i, (x, y) in enumerate(LAMPS):
        d = dist_to_loop_centerline(x, y)
        if d < HALF_PATH_W + 0.12:
            issues.append(f"Lamp {i} at ({x:.2f},{y:.2f}) too close to path: d={d:.2f}")
    if issues:
        raise ValueError("Clearance violations:\n" + "\n".join(issues))
    return True


if __name__ == "__main__":
    verify_clearances()
    loop = sample_loop()
    print(f"Layout OK! Loop length = {loop[-1][4]:.2f} m, {len(loop)} pts")
    print(f"Benches={len(BENCHES)}, Trees={len(TREES)}, Strips={len(FLOWERBED_STRIPS)}, Clusters={len(FLOWER_CLUSTERS)}, Lamps={len(LAMPS)}, Obstacles={len(OBSTACLES)}")
