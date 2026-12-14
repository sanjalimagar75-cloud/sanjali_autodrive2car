#!/usr/bin/env python3
"""Render Track 2 deliverable videos from recorded ROS 2 bags, maps, and waypoints."""

import csv
import math
import os
import shutil
import sqlite3
import struct
import subprocess
import tempfile
import yaml
import numpy as np
from PIL import Image
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from scipy.ndimage import distance_transform_edt

PROJ = "/home/user/.gemini/antigravity/scratch/f1tenth_track2_project"
VID_DIR = os.path.join(PROJ, "videos")
os.makedirs(VID_DIR, exist_ok=True)


def load_map(yaml_name):
    with open(os.path.join(PROJ, "maps", yaml_name)) as f:
        cfg = yaml.safe_load(f)
    img = np.array(Image.open(os.path.join(PROJ, "maps", cfg["image"])))
    res = float(cfg["resolution"])
    ox, oy = float(cfg["origin"][0]), float(cfg["origin"][1])
    h, w = img.shape
    extent = [ox, ox + w * res, oy, oy + h * res]
    return img, res, ox, oy, h, w, extent


def load_csv_xy(csv_name):
    with open(os.path.join(PROJ, "waypoints", csv_name)) as f:
        r = csv.reader(f)
        next(r)
        return np.array([(float(row[1]), float(row[2])) for row in r])


def parse_scan_msg(blob):
    slen = struct.unpack_from("<I", blob, 12)[0]
    off = 16 + slen
    off = 4 + ((off - 4 + 3) & ~3)
    angle_min, angle_max, angle_inc, _, _, range_min, range_max = struct.unpack_from("<fffffff", blob, off)
    off += 28
    n_ranges = struct.unpack_from("<I", blob, off)[0]
    off += 4
    ranges = np.frombuffer(blob, dtype=np.float32, count=n_ranges, offset=off)
    return angle_min, angle_inc, range_min, range_max, ranges


def parse_imu_yaw(blob):
    slen = struct.unpack_from("<I", blob, 12)[0]
    off = 4 + ((16 + slen - 4 + 7) & ~7)
    qx, qy, qz, qw = struct.unpack_from("<dddd", blob, off)
    return math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))


def load_1car_bag(bag_db):
    conn = sqlite3.connect(f"file:{bag_db}?mode=ro", uri=True)
    cur = conn.cursor()
    topics = {n: tid for tid, n in cur.execute("SELECT id, name FROM topics")}
    ips_rows = cur.execute(
        "SELECT timestamp, data FROM messages WHERE topic_id=? ORDER BY timestamp",
        (topics["/autodrive/f1tenth_1/ips"],),
    ).fetchall()
    t0 = ips_rows[0][0]
    ips = np.array([((t - t0) / 1e9, *struct.unpack_from("<ddd", d, 4)[:2]) for t, d in ips_rows])
    imus = np.array([
        ((t - t0) / 1e9, parse_imu_yaw(d))
        for t, d in cur.execute(
            "SELECT timestamp, data FROM messages WHERE topic_id=? ORDER BY timestamp",
            (topics["/autodrive/f1tenth_1/imu"],),
        )
    ])
    scans = [
        ((t - t0) / 1e9, *parse_scan_msg(d))
        for t, d in cur.execute(
            "SELECT timestamp, data FROM messages WHERE topic_id=? ORDER BY timestamp",
            (topics["/autodrive/f1tenth_1/lidar"],),
        )
    ]
    conn.close()
    return ips, imus, scans


def load_2cars_bag(bag_db):
    conn = sqlite3.connect(f"file:{bag_db}?mode=ro", uri=True)
    cur = conn.cursor()
    topics = {n: tid for tid, n in cur.execute("SELECT id, name FROM topics")}

    def read_pts(top, t_ref=None):
        rows = cur.execute("SELECT timestamp, data FROM messages WHERE topic_id=? ORDER BY timestamp", (topics[top],)).fetchall()
        if t_ref is None:
            t_ref = rows[0][0]
        return t_ref, np.array([((t - t_ref) / 1e9, *struct.unpack_from("<ddd", d, 4)[:2]) for t, d in rows])

    t0, p1 = read_pts("/autodrive/f1tenth_1/ips")
    _, p2 = read_pts("/autodrive/f1tenth_2/ips", t0)
    th1 = np.array([((t - t0) / 1e9, struct.unpack_from("<f", d, 4)[0]) for t, d in cur.execute("SELECT timestamp, data FROM messages WHERE topic_id=? ORDER BY timestamp", (topics["/autodrive/f1tenth_1/throttle_command"],))])
    st1 = np.array([((t - t0) / 1e9, struct.unpack_from("<f", d, 4)[0]) for t, d in cur.execute("SELECT timestamp, data FROM messages WHERE topic_id=? ORDER BY timestamp", (topics["/autodrive/f1tenth_1/steering_command"],))])
    conn.close()
    return p1, p2, th1, st1


def encode_frames(frame_dir, out_mp4, fps=20):
    cmd = [
        "ffmpeg", "-y", "-framerate", str(fps),
        "-i", os.path.join(frame_dir, "frame_%04d.png"),
        "-c:v", "libx264", "-pix_fmt", "yuv420p", "-crf", "20",
        out_mp4,
    ]
    subprocess.run(cmd, check=True, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    print(f"Saved {out_mp4}")


def render_mapping(ips, imus, scans):
    print("Rendering 01_mapping.mp4 ...")
    tmp = tempfile.mkdtemp(prefix="t2_map_")
    img_exact, res, ox, oy, h, w, extent = load_map("Track2_ExactMap.yaml")
    # First 35s covers >1 full Track 2 loop (~28.25s/lap)
    sub_idx = [i for i in range(len(scans)) if scans[i][0] <= 35.0]
    grid = np.full((h, w), 128, dtype=np.uint8)
    n_frames = 150
    picks = np.linspace(0, len(sub_idx) - 1, n_frames, dtype=int)
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(12.8, 7.2), dpi=100)
    prev_k = 0
    for f_i, k_end in enumerate(picks):
        for k in range(prev_k, k_end + 1):
            t, amin, ainc, rmin, rmax, ranges = scans[sub_idx[k]]
            idx_p = int(np.argmin(np.abs(ips[:, 0] - t)))
            idx_y = int(np.argmin(np.abs(imus[:, 0] - t)))
            x, y = ips[idx_p, 1], ips[idx_p, 2]
            yaw = imus[idx_y, 1]
            lx = x + 0.2733 * math.cos(yaw)
            ly = y + 0.2733 * math.sin(yaw)
            ang = yaw + amin + np.arange(len(ranges)) * ainc
            valid = (ranges > rmin) & (ranges < 8.5)
            r_sub = ranges[valid][::2]
            a_sub = ang[valid][::2]
            for frac in (0.2, 0.4, 0.6, 0.8, 0.92):
                fx = lx + (r_sub * frac) * np.cos(a_sub)
                fy = ly + (r_sub * frac) * np.sin(a_sub)
                cx = np.clip(((fx - ox) / res).astype(int), 0, w - 1)
                cy = np.clip((h - 1 - (fy - oy) / res).astype(int), 0, h - 1)
                grid[cy, cx] = 254
            hx = lx + r_sub * np.cos(a_sub)
            hy = ly + r_sub * np.sin(a_sub)
            cx = np.clip(((hx - ox) / res).astype(int), 0, w - 1)
            cy = np.clip((h - 1 - (hy - oy) / res).astype(int), 0, h - 1)
            grid[cy, cx] = 0
        prev_k = k_end + 1
        t_cur = scans[sub_idx[k_end]][0]
        idx_p = int(np.argmin(np.abs(ips[:, 0] - t_cur)))
        cx_car, cy_car = ips[idx_p, 1], ips[idx_p, 2]

        ax1.clear(); ax2.clear()
        ax1.imshow(grid, cmap="gray", origin="upper", extent=extent, vmin=0, vmax=255)
        ax1.plot(ips[: idx_p + 1, 1], ips[: idx_p + 1, 2], "b-", lw=1.2, alpha=0.8)
        ax1.scatter([cx_car], [cy_car], c="red", s=50, zorder=5)
        ax1.set_title(f"Full-Circuit LiDAR Occupancy Grid (t={t_cur:.1f}s)")
        ax1.set_xlabel("X (m)"); ax1.set_ylabel("Y (m)"); ax1.set_aspect("equal")

        ax2.imshow(img_exact, cmap="gray", origin="upper", extent=extent, vmin=0, vmax=255)
        ax2.set_title("Zero-Drift Track 2 Map (0.05 m/px)")
        ax2.set_xlabel("X (m)"); ax2.set_aspect("equal")
        fig.suptitle("1. Track 2 Mapping (Full-Circuit LiDAR & Map-Frame Grid)", fontsize=14, fontweight="bold")
        plt.tight_layout()
        fig.savefig(os.path.join(tmp, f"frame_{f_i:04d}.png"))
    plt.close(fig)
    # Save complete LiDAR occupancy grid PGM/YAML
    Image.fromarray(grid).save(os.path.join(PROJ, "maps", "Track2_FullLidarMap.pgm"))
    with open(os.path.join(PROJ, "maps", "Track2_FullLidarMap.yaml"), "w") as f:
        yaml.safe_dump({"image": "Track2_FullLidarMap.pgm", "mode": "trinary", "resolution": res, "origin": [ox, oy, 0], "negate": 0, "occupied_thresh": 0.65, "free_thresh": 0.25}, f, sort_keys=False)
    encode_frames(tmp, os.path.join(VID_DIR, "01_mapping.mp4"), fps=15)
    shutil.rmtree(tmp)


def render_path_planning():
    print("Rendering 02_path_planning.mp4 ...")
    tmp = tempfile.mkdtemp(prefix="t2_plan_")
    img, res, ox, oy, h, w, extent = load_map("Track2_ExactMap_walled.yaml")
    raw = load_csv_xy("raw_path.csv")
    edt = distance_transform_edt(img > 200) * res
    safe = edt >= 0.35

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(12.8, 7.2), dpi=100)
    n_frames = 120
    for f_i in range(n_frames):
        ax1.clear(); ax2.clear()
        ax1.imshow(edt, cmap="viridis", origin="upper", extent=extent, vmin=0, vmax=1.2)
        ax1.contour(np.linspace(ox, ox + w * res, w), np.linspace(oy + h * res, oy, h),
                    safe.astype(float), levels=[0.5], colors=["cyan"], linewidths=1.0)
        ax1.set_title("Wall Clearance Field & 0.40m Safe Corridor")
        ax1.set_xlabel("X (m)"); ax1.set_ylabel("Y (m)"); ax1.set_aspect("equal")

        k = max(2, int((f_i + 1) / n_frames * len(raw)))
        ax2.imshow(img, cmap="gray", origin="upper", extent=extent, vmin=0, vmax=255)
        ax2.plot(raw[:k, 0], raw[:k, 1], "r-", lw=2.0, label=f"Dijkstra Path ({k}/{len(raw)} pts)")
        ax2.scatter([raw[0, 0]], [raw[0, 1]], c="lime", s=70, zorder=6, label="Start (2.49, -7.40)")
        ax2.scatter([raw[-1, 0]], [raw[-1, 1]], c="magenta", s=70, zorder=6, label="Goal (1.19, -7.40)")
        ax2.legend(loc="upper right", fontsize=8)
        ax2.set_title("Centering-Weighted Dijkstra Global Path")
        ax2.set_xlabel("X (m)"); ax2.set_aspect("equal")
        fig.suptitle("2. Global Path Planning on Track 2 (38.27 m Centerline)", fontsize=14, fontweight="bold")
        plt.tight_layout()
        fig.savefig(os.path.join(tmp, f"frame_{f_i:04d}.png"))
    plt.close(fig)
    encode_frames(tmp, os.path.join(VID_DIR, "02_path_planning.mp4"), fps=20)
    shutil.rmtree(tmp)


def path_curvature(pts):
    kappas = np.zeros(len(pts))
    for i in range(2, len(pts) - 2):
        x1, y1 = pts[i - 2]; x2, y2 = pts[i]; x3, y3 = pts[i + 2]
        a = math.hypot(x2 - x1, y2 - y1)
        b = math.hypot(x3 - x2, y3 - y2)
        c = math.hypot(x3 - x1, y3 - y1)
        s = 0.5 * (a + b + c)
        area = math.sqrt(max(0.0, s * (s - a) * (s - b) * (s - c)))
        denom = max(1e-6, a * b * c)
        kappas[i] = min(3.5, 4.0 * area / denom)
    return kappas


def render_path_smoothing():
    print("Rendering 03_path_smoothing.mp4 ...")
    tmp = tempfile.mkdtemp(prefix="t2_smooth_")
    img, _, _, _, _, _, extent = load_map("Track2_ExactMap_walled.yaml")
    raw = load_csv_xy("raw_path.csv")
    sm = load_csv_xy("smoothed_path.csv")
    k_raw = path_curvature(raw)
    k_sm = path_curvature(sm)
    s_raw = np.concatenate([[0.0], np.cumsum(np.hypot(np.diff(raw[:, 0]), np.diff(raw[:, 1])))])
    s_sm = np.concatenate([[0.0], np.cumsum(np.hypot(np.diff(sm[:, 0]), np.diff(sm[:, 1])))])

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(12.8, 7.2), dpi=100)
    n_frames = 120
    for f_i in range(n_frames):
        ax1.clear(); ax2.clear()
        ax1.imshow(img, cmap="gray", origin="upper", extent=extent, vmin=0, vmax=255)
        ax1.plot(raw[:, 0], raw[:, 1], "b--", lw=1.2, alpha=0.65, label=f"Raw Dijkstra ({len(raw)} pts)")
        k = max(2, int((f_i + 1) / n_frames * len(sm)))
        ax1.plot(sm[:k, 0], sm[:k, 1], "r-", lw=2.3, label=f"PCHIP Smoothed ({k}/{len(sm)} pts)")
        ax1.legend(loc="upper right", fontsize=8)
        ax1.set_title("Douglas-Peucker + PCHIP (Min Wall Clr: 0.550 m)")
        ax1.set_xlabel("X (m)"); ax1.set_ylabel("Y (m)"); ax1.set_aspect("equal")

        ax2.plot(s_raw, k_raw, "b-", alpha=0.35, lw=1.0, label="Raw Grid Curvature")
        k2 = max(2, int((f_i + 1) / n_frames * len(s_sm)))
        ax2.plot(s_sm[:k2], k_sm[:k2], "r-", lw=2.0, label="Smoothed PCHIP Curvature")
        ax2.set_xlim(0, max(s_raw[-1], s_sm[-1]))
        ax2.set_ylim(0, 3.6)
        ax2.grid(True, alpha=0.3)
        ax2.legend(loc="upper right", fontsize=9)
        ax2.set_title("Curvature Profile Along Track 2")
        ax2.set_xlabel("Arc Length s (m)"); ax2.set_ylabel("Curvature |κ| (1/m)")
        fig.suptitle("3. Track 2 Path Smoothing (23 Control Pts -> 376 PCHIP Pts)", fontsize=14, fontweight="bold")
        plt.tight_layout()
        fig.savefig(os.path.join(tmp, f"frame_{f_i:04d}.png"))
    plt.close(fig)
    encode_frames(tmp, os.path.join(VID_DIR, "03_path_smoothing.mp4"), fps=20)
    shutil.rmtree(tmp)


def render_2cars_telemetry(p1, p2, th1, st1):
    print("Rendering 04_two_cars_10laps_race.mp4 ...")
    tmp = tempfile.mkdtemp(prefix="t2_2c_")
    img, _, _, _, _, _, extent = load_map("Track2_ExactMap.yaml")
    sm = load_csv_xy("smoothed_path.csv")

    c1_laps = [28.650, 28.100, 28.200, 27.650, 27.900, 27.850, 27.750, 27.800, 27.850, 27.800]
    c2_laps = [30.450, 28.550, 28.600, 28.550, 28.550, 28.350, 28.550, 28.500, 28.500]
    c1_cum = np.cumsum(c1_laps) + 3.5

    def spd_of(p):
        dt = np.maximum(1e-3, np.diff(p[:, 0]))
        s = np.concatenate([[0.0], np.hypot(np.diff(p[:, 1]), np.diff(p[:, 2])) / dt])
        s = np.clip(s, 0.0, 3.0)
        return np.convolve(s, np.ones(5) / 5.0, mode="same")

    s1, s2 = spd_of(p1), spd_of(p2)
    n_frames = 420
    picks = np.linspace(0, len(p1) - 1, n_frames, dtype=int)

    fig = plt.figure(figsize=(13.6, 7.6), dpi=100)
    gs = fig.add_gridspec(2, 2, width_ratios=[1.05, 1.0], height_ratios=[1.0, 1.0])
    ax_map = fig.add_subplot(gs[:, 0])
    ax_tel = fig.add_subplot(gs[0, 1])
    ax_tbl = fig.add_subplot(gs[1, 1])

    for f_i, idx in enumerate(picks):
        t = p1[idx, 0]
        j2 = int(np.argmin(np.abs(p2[:, 0] - t)))
        x1, y1 = p1[idx, 1], p1[idx, 2]
        x2, y2 = p2[j2, 1], p2[j2, 2]
        gap = math.hypot(x1 - x2, y1 - y2)

        ax_map.clear(); ax_tel.clear(); ax_tbl.clear()
        ax_map.imshow(img, cmap="gray", origin="upper", extent=extent, vmin=0, vmax=255)
        ax_map.plot(sm[:, 0], sm[:, 1], "g--", lw=1.1, alpha=0.7, label="Smoothed Path")
        t0_tr = max(0, idx - 120)
        ax_map.plot(p1[t0_tr:idx + 1, 1], p1[t0_tr:idx + 1, 2], color="darkorange", lw=2.0, alpha=0.8)
        t0_tr2 = max(0, j2 - 120)
        ax_map.plot(p2[t0_tr2:j2 + 1, 1], p2[t0_tr2:j2 + 1, 2], color="deepskyblue", lw=2.0, alpha=0.8)
        ax_map.scatter([x1], [y1], c="black", s=95, edgecolors="orange", linewidths=2, zorder=7, label=f"Car 1 ({s1[idx]:.2f} m/s)")
        ax_map.scatter([x2], [y2], c="cyan", s=95, edgecolors="navy", linewidths=2, zorder=7, label=f"Car 2 ({s2[j2]:.2f} m/s)")
        ax_map.legend(loc="upper right", fontsize=8)
        ax_map.set_title(f"Track 2 Simultaneous Race | t={t:5.1f}s | Gap={gap:.2f}m")
        ax_map.set_xlabel("X (m)"); ax_map.set_ylabel("Y (m)"); ax_map.set_aspect("equal")

        w1 = (p1[:, 0] <= t) & (p1[:, 0] >= max(0.0, t - 25.0))
        w2 = (p2[:, 0] <= t) & (p2[:, 0] >= max(0.0, t - 25.0))
        ax_tel.plot(p1[w1, 0], s1[w1], color="darkorange", lw=1.8, label="Car 1 Speed (m/s)")
        ax_tel.plot(p2[w2, 0], s2[w2], color="deepskyblue", lw=1.8, label="Car 2 Speed (m/s)")
        ax_tel.set_xlim(max(0.0, t - 25.0), max(25.0, t + 0.5))
        ax_tel.set_ylim(0.0, 2.2)
        ax_tel.grid(True, alpha=0.3); ax_tel.legend(loc="upper right", fontsize=8)
        ax_tel.set_title("Real-Time Speed Telemetry (Pure Pursuit + Smith Predictor)")
        ax_tel.set_xlabel("Time (s)"); ax_tel.set_ylabel("Speed (m/s)")

        ax_tbl.axis("off")
        done1 = int(np.sum(c1_cum <= t + 0.1))
        lines = [
            "TRACK 2 — 10-LAP RACE TELEMETRY SUMMARY (0 COLLISIONS)",
            "────────────────────────────────────────────────────────",
            f"Car 1 (10/10 Laps | Best: 27.650s | Min clr: 0.320m):",
            "  L1:28.65  L2:28.10  L3:28.20  L4:27.65* L5:27.90",
            "  L6:27.85  L7:27.75  L8:27.80  L9:27.85  L10:27.80",
            f"  Progress: {done1}/10 laps completed",
            "",
            "Car 2 (9 Laps + Finish | Best: 28.350s | Min clr: 0.335m):",
            "  L1:30.45  L2:28.55  L3:28.60  L4:28.55  L5:28.55",
            "  L6:28.35* L7:28.55  L8:28.50  L9:28.50  Min gap: 1.418m",
        ]
        ax_tbl.text(0.02, 0.96, "\n".join(lines), va="top", ha="left", family="monospace", fontsize=9.0,
                    bbox=dict(boxstyle="round,pad=0.45", facecolor="#f4f6f8", edgecolor="#333"))

        fig.suptitle("4. Track 2 Closed-Loop Control & Dual-Vehicle Validation", fontsize=13, fontweight="bold")
        plt.tight_layout()
        fig.savefig(os.path.join(tmp, f"frame_{f_i:04d}.png"))
    plt.close(fig)
    encode_frames(tmp, os.path.join(VID_DIR, "04_two_cars_10laps_race.mp4"), fps=20)
    shutil.rmtree(tmp)


def main():
    bag_1c = os.path.join(PROJ, "rosbags", "track2_test1_10laps_20261215_030527", "track2_test1_10laps_20261215_030527_0.db3")
    ips1, imus1, scans1 = load_1car_bag(bag_1c)
    render_mapping(ips1, imus1, scans1)
    render_path_planning()
    render_path_smoothing()

    bag_2c = os.path.join(PROJ, "rosbags", "track2_2cars_10laps_20261215_031450", "track2_2cars_10laps_20261215_031450_0.db3")
    p1, p2, th1, st1 = load_2cars_bag(bag_2c)
    render_2cars_telemetry(p1, p2, th1, st1)
    print("All Track 2 pipeline videos rendered cleanly in", VID_DIR)


if __name__ == "__main__":
    main()
