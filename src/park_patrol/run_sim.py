"""启动 Gazebo 11 gzserver + PK-03 控制录制节点的统一运行脚本。"""
import argparse
import os
import signal
import subprocess
import sys
import time
from datetime import datetime
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from park_patrol import layout as L
from park_patrol.world_gen import generate_world


def main():
    p = argparse.ArgumentParser(description="运行 PK-03 公园四轮阿克曼无人巡游车仿真")
    p.add_argument("--out", default="", help="输出目录（默认 runs/<timestamp>）")
    p.add_argument("--smoke", action="store_true", help="仅运行 12 秒烟雾测试")
    p.add_argument("--speed", type=float, default=1.0, help="Gazebo real_time_update_rate 倍率")
    args = p.parse_args()

    out_dir = Path(args.out) if args.out else L.RUNS / ("smoke" if args.smoke else datetime.now().strftime("lap_%m%d_%H%M%S"))
    out_dir.mkdir(parents=True, exist_ok=True)
    world_path = out_dir / "park.world"
    generate_world(world_path, speed=args.speed)

    env = os.environ.copy()
    env.setdefault("DISPLAY", ":0")

    gz_log = (out_dir / "gazebo.log").open("w")
    ctrl_log = (out_dir / "controller.log").open("w")

    gz = subprocess.Popen(
        ["gzserver", "-s", "libgazebo_ros_init.so", "-s", "libgazebo_ros_factory.so", str(world_path)],
        stdout=gz_log, stderr=gz_log, env=env, start_new_session=True,
    )
    print(f"Started gzserver (pid={gz.pid}), world={world_path}", flush=True)
    time.sleep(2.5)

    max_t = 12.0 if args.smoke else 110.0
    ctrl_cmd = [
        "/usr/bin/python3", "-s",
        str(Path(__file__).resolve().parent / "controller.py"),
        "--out", str(out_dir),
        "--max-sim-t", str(max_t),
    ]
    ctrl = subprocess.Popen(ctrl_cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, env=env, start_new_session=True)
    print(f"Started controller (pid={ctrl.pid}), out={out_dir}", flush=True)

    t0 = time.monotonic()
    wall_timeout = 180.0 if args.smoke else 600.0
    try:
        while True:
            line = ctrl.stdout.readline()
            if line:
                sys.stdout.write(line)
                sys.stdout.flush()
                ctrl_log.write(line)
                ctrl_log.flush()
            if ctrl.poll() is not None:
                break
            if gz.poll() is not None:
                raise RuntimeError(f"gzserver exited unexpectedly with code {gz.returncode}")
            if time.monotonic() - t0 > wall_timeout:
                raise TimeoutError(f"Simulation exceeded wall timeout ({wall_timeout}s)")
    finally:
        for pr in (ctrl, gz):
            if pr.poll() is None:
                try:
                    os.killpg(os.getpgid(pr.pid), signal.SIGINT)
                except ProcessLookupError:
                    pass
        for pr in (ctrl, gz):
            try:
                pr.wait(timeout=5)
            except subprocess.TimeoutExpired:
                try:
                    os.killpg(os.getpgid(pr.pid), signal.SIGKILL)
                except ProcessLookupError:
                    pass
                pr.wait()
        gz_log.close()
        ctrl_log.close()
    print(f"Run finished. Exit code={ctrl.returncode}, outputs in {out_dir}", flush=True)


if __name__ == "__main__":
    main()
