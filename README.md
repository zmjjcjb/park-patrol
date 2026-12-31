# 公园巡游 · PK-03 四轮阿克曼无人巡游车仿真

基于 **ROS 2 Humble + Gazebo Classic 11 + Blender 5.3.1** 搭建的公园四轮阿克曼无人巡游车仿真系统（核心建模与控制代码仓库）。

## 预览效果

| Blender 车模与公园场景（直行） | Blender 车模与前轮转向（+26°） |
| :---: | :---: |
| ![PK-03 直行](media/preview_car_34.png) | ![PK-03 前轮转向](media/preview_car_steered.png) |

| 北侧花坛避障与实时 2D 激光建图 | 弯道轮组特写与阿克曼差角遥测 |
| :---: | :---: |
| ![避障仿真](media/verify_frame_33s_v2.png) | ![弯道轮组特写](media/verify_frame_50s_v2.png) |

## 核心特性

- **晴日公园三维建模（Blender 5.3.1 → COLLADA 1.4.1 `.dae`）**：
  - 28 m × 21 m 翠湖生态公园场景，环形观光石板步道周长 53.47 m。
  - 含 **18 棵树**（橡树、粉色樱花树、松树）、**12 把公园长椅**（木条座椅 + 铸铁扶手椅架）、**中央双层圆形花坛 + 8 座沿路长条花坛 + 8 组圆形花丛**（多瓣彩色 3D 花朵）、木质入口拱门、8 盏复古路灯、白色围栏绿篱，以及 2 处临时养护锥桶路障。
- **四轮实物理车模（`PK-03`）**：
  - 大尺寸深花纹橡胶轮胎（直径 27 cm、宽 9.5 cm、18 组错落胎块、5 辐银色轮毂 + 橙色轮圈标识与独立转向节/刹车卡钳）。
  - 自定义 Gazebo 插件 `plugins/park_ackermann.cpp`（`libpark_ackermann.so`），基于 ODE 隐式关节速度伺服实现真实四轮滚动与阿克曼内外前轮差角转向，发布 `/odom`、`/joint_states` 与 `/vehicle/telemetry`。
- **自主巡游、在线建图与动态避障**：
  - `src/park_patrol/controller.py` 实现在线 2D log-odds 激光栅格建图（`/map`）、Frenet 横向偏移避障规划与 Pure-Pursuit 阿克曼跟踪。
  - 完整一圈（53.47 m）实测：`61.17 s` 完成返航停靠、`0` 次急停、最近激光净空 `0.588 m`、最大横滚/俯仰 `< 0.01°`。
- **多机位仪表盘视频合成**：
  - `src/park_patrol/make_video.py` 可将仿真录制的 5 路同步相机画面、激光建图、前轮转向示意图与运动遥测曲线合成 1920×1080 25fps H.264 演示视频。

## 目录结构

```text
.
├── CMakeLists.txt
├── package.xml
├── env.sh                        # 隔离 ROS 域 (78) 与 Gazebo 端口 (17978)
├── plugins/
│   └── park_ackermann.cpp        # Gazebo ODE 四轮阿克曼驱动插件
├── blender/
│   ├── gen_textures.py           # 公园草坪/石板/AO阴影/木纹/树皮/标牌贴图生成
│   ├── collada_export.py         # Blender 5.3 兼容 COLLADA 1.4.1 导出器
│   └── build_assets.py           # 车模、树木、长椅、花坛、路障建模与开场渲染
├── assets/meshes/
│   ├── *.dae                     # 18 个导出模型（车体/轮组/转向节/树/椅/花坛/路障等）
│   └── textures/*.png            # 6 张程序化贴图
├── src/park_patrol/
│   ├── __init__.py
│   ├── layout.py                 # 公园坐标与几何尺寸单一真值源
│   ├── world_gen.py              # Gazebo SDF 世界与四轮车辆模型生成
│   ├── controller.py             # 2D 建图、Frenet 避障、阿克曼跟踪与多视角录制
│   ├── run_sim.py                # 一键启动 Gazebo 与控制录制节点
│   └── make_video.py             # 1080p 多机位工程仪表盘视频合成
└── media/
    ├── preview_car_34.png        # 车模直行预览
    ├── preview_car_steered.png   # 前轮转向预览
    ├── verify_frame_33s_v2.png   # 避障场景截图
    └── verify_frame_50s_v2.png   # 弯道轮组特写截图
```

## 快速运行

环境依赖：Ubuntu 22.04、ROS 2 Humble、Gazebo Classic 11、系统 Python 3（`numpy`、`opencv`、`Pillow`），可选 Blender 5.3.1 与 `ffmpeg`。

```bash
# 1. 加载隔离环境并编译阿克曼 Gazebo 插件
source env.sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j 4

# 2. （可选）重新生成贴图与 Blender .dae 模型
/usr/bin/python3 -s blender/gen_textures.py
/snap/bin/blender --background --python blender/build_assets.py -- --no-hero

# 3. 运行 12 s 烟雾测试或完整一圈自主巡游（需要图形 DISPLAY）
/usr/bin/python3 -s src/park_patrol/run_sim.py --smoke --out runs/smoke
/usr/bin/python3 -s src/park_patrol/run_sim.py --out runs/lap_full

# 4. 合成 1080p 演示视频
/usr/bin/python3 -s src/park_patrol/make_video.py --run runs/lap_full --out 公园无人巡游车演示视频.mp4
```

> 说明：本仓库仅包含核心建模资产、插件与仿真/合成代码；运行时数据（`runs/`）、编译产物（`build/`）、序列帧（`media/hero_frames/`）及完整视频（`*.mp4`）已通过 `.gitignore` 排除。
