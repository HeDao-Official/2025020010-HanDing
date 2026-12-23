import csv
import json
import math
from pathlib import Path
import matplotlib.pyplot as plt

# 墙面真值参数（与任务 1 一致）
A = 2.0  # 前墙 x = 2.0 m
B = 1.5  # 左墙 y = 1.5 m

CODE_DIR = Path(__file__).resolve().parent
IMG_DIR = CODE_DIR.parent / "img"
IMG_DIR.mkdir(parents=True, exist_ok=True)

SCAN_PATH = CODE_DIR / "scan.json"
CSV_PATH = CODE_DIR / "points_laser.csv"
PLOT_PATH = IMG_DIR / "4-2-1-laser-points.png"


def main():
    with open(SCAN_PATH, "r", encoding="utf-8") as f:
        scan = json.load(f)

    angle_min = scan["angle_min_deg"]
    angle_inc = scan["angle_increment_deg"]
    r_min = scan["range_min_m"]
    r_max = scan["range_max_m"]
    ranges = scan["ranges_m"]

    rows = []
    max_wall_err = 0.0

    print(
        f"{'beam_id':>7} | {'angle_deg':>9} | {'range_m':>10} | "
        f"{'x_laser_m':>10} | {'y_laser_m':>10} | {'wall_err_m':>10}"
    )
    print("-" * 74)

    for beam_id, r in enumerate(ranges):
        if r is None or isinstance(r, bool) or not isinstance(r, (int, float)):
            continue
        if not math.isfinite(r) or r < r_min or r > r_max:
            continue

        angle_deg = angle_min + beam_id * angle_inc
        rad = math.radians(angle_deg)
        x_laser = r * math.cos(rad)
        y_laser = r * math.sin(rad)

        # 计算点到两面墙的最小法向偏差（验证是否落在墙线上）
        err_front = abs(x_laser - A)
        err_left = abs(y_laser - B)
        wall_err = min(err_front, err_left)
        max_wall_err = max(max_wall_err, wall_err)

        rows.append({
            "beam_id": beam_id,
            "angle_deg": f"{angle_deg:.2f}",
            "range_m": f"{r:.6f}",
            "x_laser_m": f"{x_laser:.6f}",
            "y_laser_m": f"{y_laser:.6f}",
            "_x": x_laser,
            "_y": y_laser,
        })

        print(
            f"{beam_id:>7} | {angle_deg:>9.2f} | {r:>10.6f} | "
            f"{x_laser:>10.6f} | {y_laser:>10.6f} | {wall_err:>10.7f}"
        )

    # 1. 写入 points_laser.csv（严格按任务书规定表头）
    fieldnames = ["beam_id", "angle_deg", "range_m", "x_laser_m", "y_laser_m"]
    with open(CSV_PATH, "w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=fieldnames)
        writer.writeheader()
        for row in rows:
            writer.writerow({k: row[k] for k in fieldnames})

    print(f"\n有效点数: {len(rows)} | 最大墙线偏差: {max_wall_err:.7f} m (要求 <= 0.001 m)")
    print(f"雷达点表已保存至: {CSV_PATH}")

    # 2. 绘制等比例墙面与投影点图
    fig, ax = plt.subplots(figsize=(8, 6), dpi=150)

    # 绘制理论前墙与左墙
    ax.plot([A, A], [-1.5, B], color="#1f77b4", linewidth=2.8, label=f"Front Wall (x = {A:.1f} m)")
    ax.plot([-2.9, A], [B, B], color="#2ca02c", linewidth=2.8, label=f"Left Wall (y = {B:.1f} m)")

    # 绘制雷达原点
    ax.scatter([0], [0], color="red", marker="^", s=95, zorder=6, label="Laser Origin (0, 0)")

    # 绘制各有效射线与投影点
    xs = [row["_x"] for row in rows]
    ys = [row["_y"] for row in rows]
    for row in rows:
        ax.plot([0, row["_x"]], [0, row["_y"]], color="gray", linestyle="--", linewidth=0.7, alpha=0.45)
        ax.annotate(
            f"#{row['beam_id']}",
            (row["_x"], row["_y"]),
            textcoords="offset points",
            xytext=(5, 5),
            fontsize=8,
            color="#333333",
        )

    ax.scatter(xs, ys, color="#d62728", s=38, zorder=5, label="Projected Laser Points")

    # 高亮标记两束用于手算核对的点 (#4 前墙 30°, #6 左墙 60°)
    for target_id, label_txt in [(4, "Hand-Check #4 (30 deg)"), (6, "Hand-Check #6 (60 deg)")]:
        match = next(row for row in rows if row["beam_id"] == target_id)
        ax.scatter(
            [match["_x"]],
            [match["_y"]],
            facecolors="none",
            edgecolors="#ff7f0e",
            linewidths=2.0,
            s=130,
            zorder=7,
            label=label_txt,
        )

    ax.set_xlim(-3.0, 2.6)
    ax.set_ylim(-1.6, 2.0)
    ax.set_aspect("equal", adjustable="box")  # 严格等比例坐标轴
    ax.grid(True, linestyle=":", alpha=0.6)
    ax.set_xlabel("x_laser (m)")
    ax.set_ylabel("y_laser (m)")
    ax.set_title("Laser Frame: Orthogonal Walls & Projected Scan Points (Equal Aspect)")
    ax.legend(loc="lower left", fontsize=8.5)

    plt.tight_layout()
    plt.savefig(PLOT_PATH)
    plt.close()
    print(f"等比例墙面图已保存至: {PLOT_PATH}")


if __name__ == "__main__":
    main()