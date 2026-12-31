"""生成自包含的 Gazebo Classic 11 翠湖生态公园世界与 PK-03 四轮阿克曼小车 SDF。"""
import math
from itertools import count
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from park_patrol import layout as L

_uid = count()


def vec(t):
    return " ".join(f"{n:.6g}" for n in t)


def box_geom(sx, sy, sz):
    return f"<box><size>{vec((sx, sy, sz))}</size></box>"


def cyl_geom(r, h):
    return f"<cylinder><radius>{r:.5g}</radius><length>{h:.5g}</length></cylinder>"


def mesh_vis(name, pos=(0, 0, 0), rot=(0, 0, 0), scale=(1, 1, 1)):
    path = L.MESHES / f"{name}.dae"
    if not path.is_file():
        raise FileNotFoundError(f"Missing mesh {path}")
    sc = f"<scale>{vec(scale)}</scale>" if scale != (1, 1, 1) else ""
    return (
        f'<visual name="v{next(_uid)}"><pose>{vec((*pos, *rot))}</pose>'
        f"<geometry><mesh><uri>file://{path}</uri>{sc}</mesh></geometry></visual>\n"
    )


def col_elem(shape, pos=(0, 0, 0), rot=(0, 0, 0), surface=""):
    return (
        f'<collision name="c{next(_uid)}"><pose>{vec((*pos, *rot))}</pose>'
        f"<geometry>{shape}</geometry>{surface}</collision>\n"
    )


def cam_sensor(name, frame, pose, width, height, rate, fov, clip_near=0.08, clip_far=60.0):
    return f"""<sensor name="{name}" type="camera">
      <pose>{pose}</pose>
      <always_on>true</always_on>
      <update_rate>{rate}</update_rate>
      <camera>
        <horizontal_fov>{fov}</horizontal_fov>
        <image><width>{width}</width><height>{height}</height><format>R8G8B8</format></image>
        <clip><near>{clip_near}</near><far>{clip_far}</far></clip>
      </camera>
      <plugin name="{name}_plugin" filename="libgazebo_ros_camera.so">
        <camera_name>{name}</camera_name>
        <frame_name>{frame}</frame_name>
      </plugin>
    </sensor>\n"""


def park_scene_xml():
    parts = []
    # High-friction ground plane collision
    g_surf = (
        "<surface><friction><ode><mu>1.25</mu><mu2>1.25</mu2></ode></friction>"
        "<contact><ode><kp>400000</kp><kd>300</kd></ode></contact></surface>"
    )
    parts.append(col_elem(box_geom(34.0, 26.0, 0.2), (0, 0, -0.10), surface=g_surf))
    parts.append(mesh_vis("park_ground", (0, 0, 0.0)))

    # Trees (trunk collision for realistic 2D LiDAR returns)
    for tx, ty, species, sc, yaw in L.TREES:
        parts.append(mesh_vis(f"tree_{species}", (tx, ty, 0.0), (0, 0, yaw), (sc, sc, sc)))
        parts.append(col_elem(cyl_geom(0.18 * sc, 1.8), (tx, ty, 0.90)))

    # Park benches
    for bx, by, yaw in L.BENCHES:
        parts.append(mesh_vis("park_bench", (bx, by, 0.0), (0, 0, yaw)))
        parts.append(col_elem(box_geom(1.50, 0.58, 0.85), (bx, by, 0.425), (0, 0, yaw)))

    # Central circular flowerbed
    parts.append(mesh_vis("flowerbed_round", (0, 0, 0.0)))
    parts.append(col_elem(cyl_geom(L.CENTRAL_BED_RADIUS, 0.65), (0, 0, 0.325)))

    # Roadside strip flowerbeds
    for fx, fy, yaw in L.FLOWERBED_STRIPS:
        parts.append(mesh_vis("flowerbed_strip", (fx, fy, 0.0), (0, 0, yaw)))
        parts.append(col_elem(box_geom(2.20, 0.85, 0.55), (fx, fy, 0.275), (0, 0, yaw)))

    # Round flower clusters
    for fx, fy in L.FLOWER_CLUSTERS:
        parts.append(mesh_vis("flower_cluster", (fx, fy, 0.0)))
        parts.append(col_elem(cyl_geom(0.78, 0.55), (fx, fy, 0.275)))

    # Classic park lamp posts
    for lx, ly in L.LAMPS:
        parts.append(mesh_vis("park_lamp", (lx, ly, 0.0)))
        parts.append(col_elem(cyl_geom(0.09, 2.4), (lx, ly, 1.20)))

    # Entrance archway (collision ONLY on the two side pillars -> clear drive-through!)
    ax, ay, ayaw = L.ARCH_POS
    parts.append(mesh_vis("park_arch", (ax, ay, 0.0), (0, 0, ayaw)))
    for sy in (-1, 1):
        parts.append(col_elem(box_geom(0.34, 0.34, 2.6), (ax, ay + sy * 1.85, 1.30)))

    # Perimeter picket fence + green hedge around ±FENCE_X, ±FENCE_Y
    fx_max = L.FENCE_X
    fy_max = L.FENCE_Y
    # North & South edges
    nx = int(round((2.0 * fx_max) / 2.0))
    for i in range(nx):
        px = -fx_max + 1.0 + i * 2.0
        parts.append(mesh_vis("park_fence_seg", (px, fy_max, 0.0), (0, 0, math.pi)))
        parts.append(mesh_vis("park_fence_seg", (px, -fy_max, 0.0), (0, 0, 0.0)))
    # East & West edges
    ny = int(round((2.0 * fy_max) / 2.0))
    for j in range(ny):
        py = -fy_max + 1.0 + j * 2.0
        parts.append(mesh_vis("park_fence_seg", (fx_max, py, 0.0), (0, 0, math.pi / 2)))
        parts.append(mesh_vis("park_fence_seg", (-fx_max, py, 0.0), (0, 0, -math.pi / 2)))
    # Perimeter collision walls
    parts.append(col_elem(box_geom(2 * fx_max + 1, 0.3, 1.2), (0, fy_max + 0.15, 0.6)))
    parts.append(col_elem(box_geom(2 * fx_max + 1, 0.3, 1.2), (0, -fy_max - 0.15, 0.6)))
    parts.append(col_elem(box_geom(0.3, 2 * fy_max + 1, 1.2), (fx_max + 0.15, 0, 0.6)))
    parts.append(col_elem(box_geom(0.3, 2 * fy_max + 1, 1.2), (-fx_max - 0.15, 0, 0.6)))

    # 2 temporary park maintenance roadblock obstacles
    for name, ox, oy, oyaw in L.OBSTACLES:
        parts.append(mesh_vis("roadblock", (ox, oy, 0.0), (0, 0, oyaw)))
        parts.append(col_elem(box_geom(0.42, 0.86, 0.72), (ox, oy, 0.36), (0, 0, oyaw)))

    # World cameras (mounted on static park_scene link)
    # 1) Panoramic park overview (south side looking north over full loop + central flowerbed)
    parts.append(cam_sensor("cam_overview", "world", "0.0 -18.2 14.8 0 0.68 1.5707963", 1240, 860, 25, 1.02))
    # 2) Scenic ground-level camera near north inner flowerbed watching Obstacle 1 S-curve avoidance!
    # Obstacle 1 is at (0.6, 5.68); look slightly right/east from (-2.6, 2.55) so car enters cleanly on right and curves toward camera left!
    parts.append(cam_sensor("cam_scenic", "world", "-2.4 2.65 1.18 0 0.16 0.72", 1240, 860, 25, 1.14))

    return f'<model name="park_scene"><static>true</static><link name="ground">{"".join(parts)}</link></model>'


def inertia_xml(mass, ixx, iyy, izz, pos=(0, 0, 0)):
    return (
        f"<inertial><pose>{vec(pos)} 0 0 0</pose><mass>{mass}</mass>"
        f"<inertia><ixx>{ixx}</ixx><iyy>{iyy}</iyy><izz>{izz}</izz></inertia></inertial>"
    )


def robot_xml():
    hx = L.WHEELBASE / 2.0   # 0.28
    hy = L.TRACK_WIDTH / 2.0 # 0.27
    wr = L.WHEEL_RADIUS      # 0.135
    tire_surf = (
        "<surface><friction><ode><mu>1.25</mu><mu2>1.25</mu2></ode></friction>"
        "<contact><ode><kp>350000</kp><kd>250</kd><min_depth>0.0001</min_depth>"
        "<max_vel>0.5</max_vel></ode></contact></surface>"
    )

    body = f"""<link name="base_link">
      {inertia_xml(16.0, 0.45, 0.95, 1.15, (0.0, 0.0, 0.22))}
      {col_elem(box_geom(0.84, 0.30, 0.24), (0.0, 0.0, 0.28))}
      {mesh_vis("chassis_body")}
      <sensor name="lidar" type="ray">
        <pose>0.04 0.0 0.51 0 0 0</pose>
        <always_on>true</always_on>
        <update_rate>20</update_rate>
        <ray>
          <scan><horizontal><samples>360</samples><resolution>1</resolution>
            <min_angle>-3.14159265</min_angle><max_angle>3.14159265</max_angle>
          </horizontal></scan>
          <range><min>0.38</min><max>14.0</max><resolution>0.01</resolution></range>
          <noise><type>gaussian</type><mean>0.0</mean><stddev>0.005</stddev></noise>
        </ray>
        <plugin name="scan_plugin" filename="libgazebo_ros_ray_sensor.so">
          <ros><remapping>~/out:=scan</remapping></ros>
          <output_type>sensor_msgs/LaserScan</output_type>
          <frame_name>lidar_link</frame_name>
        </plugin>
      </sensor>
      {cam_sensor("cam_onboard", "camera_link", "0.42 0.0 0.37 0 0.07 0", 592, 224, 25, 1.28, clip_near=0.05)}
      {cam_sensor("cam_chase", "base_link", "-1.95 -1.30 1.05 0 0.30 0.56", 1240, 860, 25, 1.08, clip_near=0.08)}
      {cam_sensor("cam_wheel", "base_link", "1.45 1.02 0.48 0 0.16 -2.52", 1240, 860, 25, 0.96, clip_near=0.08)}
    </link>"""

    # Front steering knuckles + front wheels
    fl_steer = f"""<link name="fl_steer_link">
      <pose>{hx} {hy} {wr} 0 0 0</pose>
      {inertia_xml(0.45, 0.002, 0.002, 0.002)}
      {mesh_vis("steer_knuckle_l")}
    </link>
    <joint name="fl_steer_joint" type="revolute">
      <parent>base_link</parent><child>fl_steer_link</child>
      <axis><xyz>0 0 1</xyz><limit><lower>-0.52</lower><upper>0.52</upper><effort>40</effort><velocity>4</velocity></limit>
      <dynamics><damping>0.05</damping></dynamics></axis>
    </joint>"""

    fr_steer = f"""<link name="fr_steer_link">
      <pose>{hx} {-hy} {wr} 0 0 0</pose>
      {inertia_xml(0.45, 0.002, 0.002, 0.002)}
      {mesh_vis("steer_knuckle_r")}
    </link>
    <joint name="fr_steer_joint" type="revolute">
      <parent>base_link</parent><child>fr_steer_link</child>
      <axis><xyz>0 0 1</xyz><limit><lower>-0.52</lower><upper>0.52</upper><effort>40</effort><velocity>4</velocity></limit>
      <dynamics><damping>0.05</damping></dynamics></axis>
    </joint>"""

    def wheel_block(name, parent, pos, mesh_name):
        return f"""<link name="{name}_link">
          <pose>{vec(pos)} 0 0 0</pose>
          {inertia_xml(1.2, 0.008, 0.012, 0.008)}
          {col_elem(cyl_geom(wr, 0.090), (0, 0, 0), (math.pi / 2, 0, 0), surface=tire_surf)}
          {mesh_vis(mesh_name)}
        </link>
        <joint name="{name}_joint" type="revolute">
          <parent>{parent}</parent><child>{name}_link</child>
          <axis><xyz>0 1 0</xyz><dynamics><damping>0.01</damping></dynamics></axis>
        </joint>"""

    wheels = (
        wheel_block("fl_wheel", "fl_steer_link", (hx, hy, wr), "wheel_left")
        + wheel_block("fr_wheel", "fr_steer_link", (hx, -hy, wr), "wheel_right")
        + wheel_block("rl_wheel", "base_link", (-hx, hy, wr), "wheel_left")
        + wheel_block("rr_wheel", "base_link", (-hx, -hy, wr), "wheel_right")
    )

    turret = f"""<link name="lidar_turret_link">
      <pose>0.04 0.0 0.46 0 0 0</pose>
      {inertia_xml(0.05, 0.0002, 0.0002, 0.0002)}
      {mesh_vis("lidar_turret")}
    </link>
    <joint name="lidar_turret_joint" type="revolute">
      <parent>base_link</parent><child>lidar_turret_link</child>
      <axis><xyz>0 0 1</xyz><dynamics><damping>0.002</damping></dynamics></axis>
    </joint>"""

    return (
        f'<model name="pk03_rover"><pose>{L.START_X} {L.START_Y} 0.003 0 0 {L.START_YAW}</pose>'
        + body + fl_steer + fr_steer + wheels + turret
        + '<plugin name="ackermann_ctrl" filename="libpark_ackermann.so"/></model>'
    )


def generate_world(dest: Path, speed: float = 1.0):
    dest.parent.mkdir(parents=True, exist_ok=True)
    xml = f"""<?xml version="1.0"?>
<sdf version="1.6">
  <world name="emerald_park">
    <physics type="ode">
      <max_step_size>0.001</max_step_size>
      <real_time_update_rate>{int(round(1000 * speed))}</real_time_update_rate>
      <ode>
        <solver><type>quick</type><iters>80</iters></solver>
        <constraints><cfm>0.0000001</cfm><erp>0.25</erp></constraints>
      </ode>
    </physics>
    <scene>
      <ambient>0.48 0.50 0.52 1</ambient>
      <background>0.54 0.78 0.96 1</background>
      <shadows>true</shadows>
      <grid>false</grid>
    </scene>
    <light type="directional" name="sun">
      <cast_shadows>true</cast_shadows>
      <pose>0 0 18 0 0 0</pose>
      <diffuse>0.72 0.69 0.63 1</diffuse>
      <specular>0.24 0.23 0.20 1</specular>
      <direction>-0.35 0.25 -0.88</direction>
    </light>
    <light type="directional" name="sky_fill">
      <cast_shadows>false</cast_shadows>
      <pose>0 0 18 0 0 0</pose>
      <diffuse>0.22 0.27 0.34 1</diffuse>
      <specular>0.04 0.04 0.04 1</specular>
      <direction>0.45 -0.35 -0.75</direction>
    </light>
    <gui>
      <camera name="user_camera"><pose>0.0 -18.2 14.8 0 0.68 1.5707963</pose></camera>
    </gui>
    {park_scene_xml()}
    {robot_xml()}
  </world>
</sdf>
"""
    dest.write_text(xml, encoding="utf-8")
    print(f"Generated world: {dest} ({len(xml)} bytes)")


if __name__ == "__main__":
    L.verify_clearances()
    generate_world(L.ASSETS / "park.world")
