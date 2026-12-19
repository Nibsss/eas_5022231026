#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
pose_analysis.py (eas_5022231026) - Soal 5
Analisis offline rosbag misi:
  (a) konversi quaternion -> yaw secara manual vs tf.transformations.euler_from_quaternion
      pada sampel pesan /odom, serta perbandingan pose /odom vs /amcl_pose;
  (b) plot lintasan /odom dan /amcl_pose (posisi + panah arah theta) di atas peta.

Pemakaian:
  rosrun eas_5022231026 pose_analysis.py --bag bags/mission.bag --map maps/map.yaml --out results/
"""
import argparse
import csv
import math
import os

import numpy as np
import yaml
import rosbag
from tf.transformations import euler_from_quaternion

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt


def yaw_manual(qx, qy, qz, qw):
    """theta = atan2(2(qw*qz + qx*qy), 1 - 2(qy^2 + qz^2))  (rotasi Z dari quaternion)."""
    return math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def read_bag(path):
    odom, amcl, status = [], [], []
    with rosbag.Bag(path) as bag:
        for topic, msg, t in bag.read_messages(topics=["/odom", "/amcl_pose", "/mission_status"]):
            ts = t.to_sec()
            if topic == "/mission_status":
                status.append((ts, msg.state))
                continue
            p = msg.pose.pose
            q = p.orientation
            row = (ts, p.position.x, p.position.y, q.x, q.y, q.z, q.w)
            (odom if topic == "/odom" else amcl).append(row)
    return np.array(odom), np.array(amcl), status


def mission_window(status):
    t0 = next((t for t, s in status if s == "RUNNING"), None)
    t1 = next((t for t, s in status if s in ("FINISHED", "STOPPED")), None)
    return t0, t1


def load_map(yaml_path):
    with open(yaml_path) as f:
        info = yaml.safe_load(f)
    img_path = info["image"]
    if not os.path.isabs(img_path):
        img_path = os.path.join(os.path.dirname(yaml_path), img_path)
    img = plt.imread(img_path)
    res = info["resolution"]
    ox, oy = info["origin"][0], info["origin"][1]
    h, w = img.shape[:2]
    return img, [ox, ox + w * res, oy, oy + h * res]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--bag", required=True)
    ap.add_argument("--map", required=True)
    ap.add_argument("--out", default="results")
    ap.add_argument("--samples", type=int, default=5, help="jumlah sampel /odom untuk tabel yaw")
    ap.add_argument("--arrow_every", type=float, default=0.8, help="jarak antar panah arah [m]")
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)

    odom, amcl, status = read_bag(a.bag)
    t0, t1 = mission_window(status)
    if t0 is None:
        t0, t1 = odom[0, 0], odom[-1, 0]
    t1 = t1 if t1 is not None else odom[-1, 0]
    odom = odom[(odom[:, 0] >= t0) & (odom[:, 0] <= t1)]
    amcl = amcl[(amcl[:, 0] >= t0 - 1.0) & (amcl[:, 0] <= t1 + 1.0)]
    print("Jendela misi: %.2f s s.d. %.2f s (%.1f s), %d pesan /odom, %d pesan /amcl_pose"
          % (t0, t1, t1 - t0, len(odom), len(amcl)))

    # ---------------- (a) yaw manual vs tf ----------------
    idx = np.linspace(0, len(odom) - 1, a.samples).astype(int)
    rows = []
    for i in idx:
        t, x, y, qx, qy, qz, qw = odom[i]
        th_m = yaw_manual(qx, qy, qz, qw)
        th_tf = euler_from_quaternion([qx, qy, qz, qw])[2]
        rows.append([t - t0, qx, qy, qz, qw, th_m, th_tf, abs(wrap(th_m - th_tf))])
    with open(os.path.join(a.out, "yaw_comparison.csv"), "w") as f:
        w = csv.writer(f)
        w.writerow(["t_rel_s", "qx", "qy", "qz", "qw", "theta_manual", "theta_tf", "abs_diff"])
        for r in rows:
            w.writerow(["%.2f" % r[0]] + ["%.6f" % v for v in r[1:7]] + ["%.3e" % r[7]])
    print("\nTabel yaw manual vs tf.transformations (/odom):")
    for r in rows:
        print("  t=%7.2f  qz=% .5f  qw=% .5f  manual=% .5f  tf=% .5f  selisih=%.2e" % (r[0], r[3], r[4], r[5], r[6], r[7]))

    # perbandingan pose /odom vs /amcl_pose pada waktu sampel yang sama
    cmp_rows = []
    for i in idx:
        t = odom[i, 0]
        j = int(np.argmin(np.abs(amcl[:, 0] - t)))
        ta, xa, ya, *qa = amcl[j]
        th_o = yaw_manual(*odom[i, 3:7])
        th_a = yaw_manual(*qa)
        cmp_rows.append([t - t0, odom[i, 1], odom[i, 2], th_o, xa, ya, th_a,
                         xa - odom[i, 1], ya - odom[i, 2], wrap(th_a - th_o), ta - t])
    with open(os.path.join(a.out, "odom_vs_amcl.csv"), "w") as f:
        w = csv.writer(f)
        w.writerow(["t_rel_s", "x_odom", "y_odom", "th_odom", "x_amcl", "y_amcl", "th_amcl",
                    "dx", "dy", "dth", "dt_amcl"])
        for r in cmp_rows:
            w.writerow(["%.3f" % v for v in r])

    # statistik selisih posisi untuk seluruh pesan /amcl_pose
    diffs = []
    for ta, xa, ya, *qa in amcl:
        i = int(np.argmin(np.abs(odom[:, 0] - ta)))
        diffs.append((ta - t0, math.hypot(xa - odom[i, 1], ya - odom[i, 2]),
                      abs(wrap(yaw_manual(*qa) - yaw_manual(*odom[i, 3:7])))))
    diffs = np.array(diffs)
    stats = {"pos_mean": diffs[:, 1].mean(), "pos_max": diffs[:, 1].max(), "pos_final": diffs[-1, 1],
             "yaw_mean": diffs[:, 2].mean(), "yaw_max": diffs[:, 2].max()}
    with open(os.path.join(a.out, "stats.yaml"), "w") as f:
        yaml.safe_dump({k: float(v) for k, v in stats.items()}, f)
    print("\nSelisih AMCL - odom: posisi rata-rata %.3f m (maks %.3f m, akhir %.3f m), yaw rata-rata %.4f rad (maks %.4f rad)"
          % (stats["pos_mean"], stats["pos_max"], stats["pos_final"], stats["yaw_mean"], stats["yaw_max"]))

    # ---------------- (b) plot lintasan ----------------
    img, ext = load_map(a.map)

    def arrows(data):
        out, last = [], None
        for r in data:
            if last is None or math.hypot(r[1] - last[0], r[2] - last[1]) >= a.arrow_every:
                out.append((r[1], r[2], yaw_manual(*r[3:7])))
                last = (r[1], r[2])
        return np.array(out)

    fig, ax = plt.subplots(figsize=(10, 7.5), dpi=200)
    ax.imshow(img, cmap="gray", extent=ext, origin="upper", vmin=0, vmax=1 if img.max() <= 1 else 255)
    ax.plot(odom[:, 1], odom[:, 2], "-", color="#1f77b4", lw=1.6, label="/odom (frame odom)")
    ax.plot(amcl[:, 1], amcl[:, 2], "-", color="#d62728", lw=1.2, label="/amcl_pose (frame map)")
    ao, aa = arrows(odom), arrows(amcl)
    L = 0.35
    ax.quiver(ao[:, 0], ao[:, 1], L * np.cos(ao[:, 2]), L * np.sin(ao[:, 2]), color="#1f77b4",
              angles="xy", scale_units="xy", scale=1, width=0.003)
    ax.quiver(aa[:, 0], aa[:, 1], L * np.cos(aa[:, 2]), L * np.sin(aa[:, 2]), color="#d62728",
              angles="xy", scale_units="xy", scale=1, width=0.003)
    ax.plot(odom[0, 1], odom[0, 2], "o", color="k", ms=6, label="awal / akhir misi")
    xs = np.r_[odom[:, 1], amcl[:, 1]]
    ys = np.r_[odom[:, 2], amcl[:, 2]]
    ax.set_xlim(xs.min() - 1.0, xs.max() + 1.0)
    ax.set_ylim(ys.min() - 1.0, ys.max() + 1.0)
    ax.set_xlabel("x [m]")
    ax.set_ylabel("y [m]")
    ax.set_aspect("equal")
    ax.grid(alpha=0.25)
    ax.legend(loc="lower left", fontsize=8)
    ax.set_title("Lintasan /odom vs /amcl_pose selama misi patroli")
    fig.savefig(os.path.join(a.out, "trajectory_odom_vs_amcl.png"), bbox_inches="tight")

    # selisih terhadap waktu
    fig2, ax2 = plt.subplots(figsize=(9, 3.2), dpi=200)
    ax2.plot(diffs[:, 0], diffs[:, 1], "-", color="#2ca02c")
    ax2.set_xlabel("waktu sejak misi dimulai [s]")
    ax2.set_ylabel("|p_amcl - p_odom| [m]")
    ax2.grid(alpha=0.3)
    fig2.savefig(os.path.join(a.out, "position_difference.png"), bbox_inches="tight")
    print("\nHasil disimpan di", os.path.abspath(a.out))


if __name__ == "__main__":
    main()
