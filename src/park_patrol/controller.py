"""PK-03 自主巡游、在线 2D 激光栅格建图、Frenet 动态避障与多视角同步录制节点。"""
import argparse
import csv
import math
import time
from pathlib import Path
import sys

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data as SENSOR_QOS
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import OccupancyGrid, Odometry, Path as RosPath
from sensor_msgs.msg import Image, LaserScan
from std_msgs.msg import Float64MultiArray

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from park_patrol import layout as L


def wrap_angle(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


class ParkController(Node):
    CAM_NAMES = ("cam_overview", "cam_chase", "cam_wheel", "cam_scenic", "cam_onboard")

    def __init__(self, out_dir: Path, max_sim_t: float = 0.0):
        super().__init__("park_patrol_controller")
        self.out_dir = out_dir
        self.out_dir.mkdir(parents=True, exist_ok=True)
        self.max_sim_t = max_sim_t
        for cname in self.CAM_NAMES:
            (self.out_dir / "frames" / cname).mkdir(parents=True, exist_ok=True)

        # Pre-sample closed stadium loop
        self.loop = L.sample_loop(ds=0.10)
        self.loop_xy = np.array([(p[0], p[1]) for p in self.loop], dtype=np.float64)
        self.loop_t = np.array([(p[2], p[3]) for p in self.loop], dtype=np.float64)
        self.loop_s = np.array([p[4] for p in self.loop], dtype=np.float64)
        self.loop_curve = np.array([p[5] for p in self.loop], dtype=bool)
        self.total_len = float(self.loop_s[-1])

        # Online 2D log-odds occupancy grid covering [-14, +14] x [-10.5, +10.5] @ 0.10 m/cell
        self.res = 0.10
        self.map_w = int(round((2 * L.WORLD_HALF_X) / self.res))   # 280
        self.map_h = int(round((2 * L.WORLD_HALF_Y) / self.res))   # 210
        self.map_ox = -L.WORLD_HALF_X
        self.map_oy = -L.WORLD_HALF_Y
        self.log_odds = np.zeros((self.map_h, self.map_w), dtype=np.float32)

        # Live vehicle state
        self.tel = None
        self.sim_t = 0.0
        self.start_sim_t = None
        self.s_idx = 0
        self.s_cur = 0.0
        self.d_active = 0.0
        self.d_min_lidar = 10.0
        self.scan_pts_world = np.zeros((0, 2), dtype=np.float32)
        self.scan_history = []
        self.images = {}
        self.done = False
        self.finish_hold_t = None

        # Recording buffers
        self.last_rec_t = -1.0
        self.rec_period = 0.04  # 25 Hz exact sim-time sync
        self.frame_idx = 0
        self.scans_rec = []
        self.local_paths_rec = []
        self.maps_rec = {}
        self.csv_file = (self.out_dir / "telemetry.csv").open("w", newline="")
        self.csv_writer = csv.writer(self.csv_file)
        self.csv_writer.writerow([
            "frame", "sim_t", "x", "y", "z", "roll", "pitch", "yaw",
            "vx", "vy", "wz", "steer_fl", "steer_fr",
            "w_fl", "w_fr", "w_rl", "w_rr",
            "delta_cmd", "v_cmd", "s_progress", "d_active", "d_min_lidar", "phase",
        ])

        # Publishers & Subscribers
        self.cmd_pub = self.create_publisher(Twist, "cmd_vel", 10)
        self.map_pub = self.create_publisher(OccupancyGrid, "map", 2)
        self.global_pub = self.create_publisher(RosPath, "global_path", 1)
        self.local_pub = self.create_publisher(RosPath, "local_path", 2)

        self.create_subscription(Float64MultiArray, "vehicle/telemetry", self.on_tel, 20)
        self.create_subscription(LaserScan, "scan", self.on_scan, SENSOR_QOS)
        for cname in self.CAM_NAMES:
            self.create_subscription(
                Image, f"{cname}/image_raw",
                lambda msg, k=cname: self.on_image(msg, k),
                SENSOR_QOS,
            )

        self.get_logger().info(f"Park controller ready. Loop length={self.total_len:.2f} m, out={self.out_dir}")

    def on_image(self, msg: Image, key: str):
        arr = np.frombuffer(msg.data, dtype=np.uint8).reshape((msg.height, msg.width, 3))
        self.images[key] = arr

    def on_scan(self, msg: LaserScan):
        if self.tel is None:
            return
        tx, ty, tyaw = float(self.tel[1]), float(self.tel[2]), float(self.tel[6])
        ranges = np.asarray(msg.ranges, dtype=np.float32)
        angles = msg.angle_min + np.arange(len(ranges), dtype=np.float32) * msg.angle_increment

        valid = np.isfinite(ranges) & (ranges >= msg.range_min) & (ranges <= msg.range_max)
        r_v = ranges[valid]
        a_v = angles[valid]

        # Sensor origin offset in body frame: (+0.04, 0.0)
        c_y, s_y = math.cos(tyaw), math.sin(tyaw)
        sx = tx + 0.04 * c_y
        sy = ty + 0.04 * s_y

        wx = sx + r_v * np.cos(tyaw + a_v)
        wy = sy + r_v * np.sin(tyaw + a_v)

        # Keep rolling 3-scan point cloud for smooth avoidance stability
        pts = np.stack([wx, wy], axis=-1) if len(wx) else np.zeros((0, 2), dtype=np.float32)
        self.scan_pts_world = pts
        self.scan_history.append(pts)
        if len(self.scan_history) > 3:
            self.scan_history.pop(0)

        # Update online 2D log-odds occupancy grid (vectorized free/occ stepping)
        if len(wx) > 0:
            # Sample free cells along every ray (fast vectorized NumPy)
            steps = np.linspace(0.05, 0.96, 18, dtype=np.float32)[None, :]
            fx = sx + (wx - sx)[:, None] * steps
            fy = sy + (wy - sy)[:, None] * steps
            fi = np.floor((fx - self.map_ox) / self.res).astype(np.int32).ravel()
            fj = np.floor((fy - self.map_oy) / self.res).astype(np.int32).ravel()
            in_b = (fi >= 0) & (fi < self.map_w) & (fj >= 0) & (fj < self.map_h)
            np.add.at(self.log_odds, (fj[in_b], fi[in_b]), -0.18)

            oi = np.floor((wx - self.map_ox) / self.res).astype(np.int32)
            oj = np.floor((wy - self.map_oy) / self.res).astype(np.int32)
            in_o = (oi >= 0) & (oi < self.map_w) & (oj >= 0) & (oj < self.map_h) & (r_v < msg.range_max - 0.15)
            np.add.at(self.log_odds, (oj[in_o], oi[in_o]), 0.95)
            np.clip(self.log_odds, -2.5, 3.5, out=self.log_odds)

    def publish_map(self):
        og = OccupancyGrid()
        og.header.frame_id = "odom"
        og.info.resolution = self.res
        og.info.width = self.map_w
        og.info.height = self.map_h
        og.info.origin.position.x = self.map_ox
        og.info.origin.position.y = self.map_oy
        og.info.origin.orientation.w = 1.0
        data = np.full(self.log_odds.shape, -1, dtype=np.int8)
        data[self.log_odds < -0.35] = 0
        data[self.log_odds > 0.65] = 100
        og.data = data.ravel().tolist()
        self.map_pub.publish(og)

    def _update_progress(self, x: float, y: float):
        # Monotonic local window search ahead/slightly behind current index
        lo = max(0, self.s_idx - 5)
        hi = min(len(self.loop_xy) - 1, self.s_idx + 45)
        seg = self.loop_xy[lo:hi + 1]
        dists = np.hypot(seg[:, 0] - x, seg[:, 1] - y)
        best = lo + int(np.argmin(dists))
        if best >= self.s_idx:
            self.s_idx = best
        self.s_cur = float(self.loop_s[self.s_idx])

    def _plan_and_control(self, x, y, yaw, elapsed):
        self._update_progress(x, y)

        # Combine recent scans for stable obstacle checks
        if self.scan_history:
            pts = np.concatenate(self.scan_history, axis=0)
        else:
            pts = np.zeros((0, 2), dtype=np.float32)

        # Minimum LiDAR distance around vehicle body
        if len(pts) > 0:
            dx = pts[:, 0] - x
            dy = pts[:, 1] - y
            d_all = np.hypot(dx, dy)
            self.d_min_lidar = float(np.min(d_all))
            # Transform into body frame for hard safety guard
            cy, sy = math.cos(yaw), math.sin(yaw)
            xb = dx * cy + dy * sy
            yb = -dx * sy + dy * cy
            fwd_close = (xb > 0.30) & (xb < 0.56) & (np.abs(yb) < 0.35)
            emergency_stop = bool(np.any(fwd_close))
        else:
            self.d_min_lidar = 10.0
            emergency_stop = False

        # Candidate Frenet lateral offsets along upcoming [s_cur + 0.4, s_cur + 4.4] m
        n_pts = len(self.loop_xy) - 1
        win_indices = [(self.s_idx + k) % n_pts for k in range(4, 46, 2)]
        win_xy = self.loop_xy[win_indices]
        win_t = self.loop_t[win_indices]
        # Left normal = (-ty, tx)
        win_n = np.stack([-win_t[:, 1], win_t[:, 0]], axis=-1)

        # Keep only obstacle returns INSIDE the paved walkway (|d_perp| < 1.55 m) so roadside benches/flowerbeds never bias centering!
        if len(pts) > 0:
            near_mask = np.hypot(pts[:, 0] - x, pts[:, 1] - y) < 5.5
            raw_near = pts[near_mask]
            if len(raw_near) > 0:
                cx_p = np.clip(raw_near[:, 0], -L.LOOP_HALF_STRAIGHT, L.LOOP_HALF_STRAIGHT)
                d_path = np.abs(np.hypot(raw_near[:, 0] - cx_p, raw_near[:, 1]) - L.LOOP_RADIUS)
                near_pts = raw_near[d_path < (L.HALF_PATH_W - 0.08)]
            else:
                near_pts = np.zeros((0, 2), dtype=np.float32)
        else:
            near_pts = np.zeros((0, 2), dtype=np.float32)

        # Evaluate lateral offsets in [-1.15, +1.15] m (staying comfortably inside ±1.60 m walkway)
        candidates = np.linspace(-1.15, 1.15, 24)
        best_d = 0.0
        best_cost = 1e9
        found_feasible = False
        for d_cand in candidates:
            rib = win_xy + d_cand * win_n  # (M, 2)
            if len(near_pts) > 0:
                diff = rib[:, None, :] - near_pts[None, :, :]
                min_d = float(np.min(np.hypot(diff[:, :, 0], diff[:, :, 1])))
            else:
                min_d = 10.0
            if min_d >= 0.58:
                cost = abs(d_cand) + 0.38 * abs(d_cand - self.d_active) - 0.12 * min(min_d, 1.2)
                if cost < best_cost:
                    best_cost = cost
                    best_d = float(d_cand)
                    found_feasible = True

        if not found_feasible and len(near_pts) > 0:
            # Fallback: pick offset maximizing clearance
            best_clr = -1.0
            for d_cand in candidates:
                rib = win_xy + d_cand * win_n
                diff = rib[:, None, :] - near_pts[None, :, :]
                min_d = float(np.min(np.hypot(diff[:, :, 0], diff[:, :, 1])))
                if min_d > best_clr:
                    best_clr = min_d
                    best_d = float(d_cand)

        # Smooth slew of active lateral offset
        dt = 0.02
        max_d_step = 0.85 * dt
        self.d_active += max(-max_d_step, min(max_d_step, best_d - self.d_active))

        # Check whether obstacle avoidance is active
        in_avoid = abs(self.d_active) > 0.14 or abs(best_d) > 0.14
        in_curve = bool(self.loop_curve[self.s_idx])

        # Build smooth local path (3.6 m ahead) blending toward d_active
        local_xy = []
        for k in range(0, 38, 2):
            idx = (self.s_idx + k) % n_pts
            p = self.loop_xy[idx]
            t = self.loop_t[idx]
            n = np.array([-t[1], t[0]])
            local_xy.append(p + self.d_active * n)
        local_xy = np.asarray(local_xy, dtype=np.float64)

        # Pure pursuit Ackermann lookahead
        ld = 1.15 if (in_avoid or in_curve) else 1.38
        # Pick first point on local path >= ld from current vehicle pos
        dists_lp = np.hypot(local_xy[:, 0] - x, local_xy[:, 1] - y)
        cand_idx = np.where(dists_lp >= ld)[0]
        target = local_xy[int(cand_idx[0])] if len(cand_idx) > 0 else local_xy[-1]

        dx_t = target[0] - x
        dy_t = target[1] - y
        cy, sy = math.cos(yaw), math.sin(yaw)
        x_b = dx_t * cy + dy_t * sy
        y_b = -dx_t * sy + dy_t * cy
        actual_ld = max(0.35, math.hypot(x_b, y_b))
        curvature = 2.0 * y_b / (actual_ld * actual_ld)
        delta_cmd = max(-0.46, min(0.46, math.atan(L.WHEELBASE * curvature)))

        # Speed schedule
        remain = self.total_len - self.s_cur
        if remain <= 0.25:
            v_cmd = 0.0
            delta_cmd = 0.0
            phase = "已返回起点停靠"
            if self.finish_hold_t is None:
                self.finish_hold_t = self.sim_t
        elif emergency_stop:
            v_cmd = 0.0
            phase = "安全近障驻车"
            self.get_logger().warning(f"Emergency stop triggered at s={self.s_cur:.2f} m, d_min={self.d_min_lidar:.2f} m")
        else:
            if in_avoid:
                v_base = 0.78
                phase = "激光雷达避障绕行"
            elif in_curve:
                v_base = 0.94
                phase = "弯道阿克曼转向"
            elif remain < 5.5:
                v_base = 0.98
                phase = "穿行拱门返航停靠"
            else:
                v_base = 1.16
                phase = "沿花坛林荫道巡航"
            ramp_up = min(1.0, max(0.25, elapsed / 1.8))
            ramp_dn = min(1.0, max(0.22, remain / 2.6))
            v_cmd = v_base * min(ramp_up, ramp_dn)

        w_cmd = v_cmd * math.tan(delta_cmd) / L.WHEELBASE
        tw = Twist()
        tw.linear.x = float(v_cmd)
        tw.angular.z = float(w_cmd)
        self.cmd_pub.publish(tw)

        return v_cmd, delta_cmd, phase, local_xy

    def on_tel(self, msg: Float64MultiArray):
        if self.done:
            return
        d = msg.data
        if len(d) < 18:
            return
        self.tel = d
        self.sim_t = float(d[0])
        if self.start_sim_t is None:
            # Wait briefly for all 5 Gazebo cameras to deliver their first frame
            if len(self.images) < len(self.CAM_NAMES):
                self.cmd_pub.publish(Twist())
                return
            self.start_sim_t = self.sim_t
            self.get_logger().info(f"All {len(self.CAM_NAMES)} cameras online at sim_t={self.sim_t:.2f}s. Starting lap!")

        elapsed = self.sim_t - self.start_sim_t
        x, y, z = float(d[1]), float(d[2]), float(d[3])
        roll, pitch, yaw = float(d[4]), float(d[5]), float(d[6])
        vx, vy, wz = float(d[7]), float(d[8]), float(d[9])
        steer_fl, steer_fr = float(d[10]), float(d[11])
        w_fl, w_fr, w_rl, w_rr = float(d[12]), float(d[13]), float(d[14]), float(d[15])

        v_cmd, delta_cmd, phase, local_xy = self._plan_and_control(x, y, yaw, elapsed)

        # Record synchronized 25 Hz snapshot
        if self.sim_t - self.last_rec_t >= self.rec_period - 1e-4:
            self.last_rec_t = self.sim_t
            idx = self.frame_idx
            for cname in self.CAM_NAMES:
                im = self.images.get(cname)
                if im is not None:
                    bgr = cv2.cvtColor(im, cv2.COLOR_RGB2BGR)
                    cv2.imwrite(
                        str(self.out_dir / "frames" / cname / f"{idx:05d}.jpg"),
                        bgr,
                        [cv2.IMWRITE_JPEG_QUALITY, 90],
                    )
            self.csv_writer.writerow([
                idx, f"{elapsed:.4f}", f"{x:.4f}", f"{y:.4f}", f"{z:.4f}",
                f"{roll:.5f}", f"{pitch:.5f}", f"{yaw:.5f}",
                f"{vx:.4f}", f"{vy:.4f}", f"{wz:.4f}",
                f"{steer_fl:.5f}", f"{steer_fr:.5f}",
                f"{w_fl:.4f}", f"{w_fr:.4f}", f"{w_rl:.4f}", f"{w_rr:.4f}",
                f"{delta_cmd:.5f}", f"{v_cmd:.4f}", f"{self.s_cur:.4f}",
                f"{self.d_active:.4f}", f"{self.d_min_lidar:.4f}", phase,
            ])
            # Store compact LiDAR & local path for crisp HUD map rendering
            if len(self.scan_pts_world) > 0:
                self.scans_rec.append(self.scan_pts_world[::2].astype(np.float32))
            else:
                self.scans_rec.append(np.zeros((0, 2), dtype=np.float32))
            self.local_paths_rec.append(local_xy.astype(np.float32))
            if idx % 5 == 0:
                # Compact int8 occupancy state
                st = np.zeros(self.log_odds.shape, dtype=np.int8)
                st[self.log_odds < -0.35] = 1   # free
                st[self.log_odds > 0.65] = 2    # occupied
                self.maps_rec[f"m{idx:05d}"] = st
                self.publish_map()
            self.frame_idx += 1

            if idx % 75 == 0:
                pct = 100.0 * self.s_cur / self.total_len
                self.get_logger().info(
                    f"t={elapsed:5.1f}s | s={self.s_cur:5.1f}/{self.total_len:.1f}m ({pct:4.1f}%) | "
                    f"v={vx:.2f}m/s | d_off={self.d_active:+.2f}m | steer=({math.degrees(steer_fl):+.1f},{math.degrees(steer_fr):+.1f})deg | {phase}"
                )

        # Finish conditions
        if self.finish_hold_t is not None and (self.sim_t - self.finish_hold_t) >= 2.0:
            self.get_logger().info(f"Lap completed cleanly in {elapsed:.2f}s! Frames={self.frame_idx}")
            self.done = True
        elif self.max_sim_t > 0 and elapsed >= self.max_sim_t:
            self.get_logger().info(f"Reached max_sim_t={self.max_sim_t:.1f}s. Frames={self.frame_idx}")
            self.done = True

    def save_and_close(self):
        self.csv_file.flush()
        self.csv_file.close()
        np.savez_compressed(
            self.out_dir / "scans.npz",
            **{f"s{i:05d}": arr for i, arr in enumerate(self.scans_rec)},
        )
        np.savez_compressed(
            self.out_dir / "local_paths.npz",
            **{f"p{i:05d}": arr for i, arr in enumerate(self.local_paths_rec)},
        )
        np.savez_compressed(self.out_dir / "maps.npz", **self.maps_rec)
        print(f"Saved {self.frame_idx} synced frames + telemetry + maps to {self.out_dir}", flush=True)


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--out", required=True)
    p.add_argument("--max-sim-t", type=float, default=0.0)
    args = p.parse_args()

    rclpy.init()
    node = ParkController(Path(args.out), args.max_sim_t)
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.05)
    except KeyboardInterrupt:
        pass
    finally:
        node.cmd_pub.publish(Twist())
        node.save_and_close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
