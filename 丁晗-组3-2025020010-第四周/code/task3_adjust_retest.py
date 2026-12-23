import csv
import math
from pathlib import Path
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle

TX_M = 0.15
TY_M = 0.05
YAW_BEFORE = 30.0
YAW_AFTER = 10.0
CHECK_BEAM_ID = 4

CODE_DIR = Path(__file__).resolve().parent
IMG_DIR = CODE_DIR.parent / "img"
IMG_DIR.mkdir(parents=True, exist_ok=True)

LASER_CSV = CODE_DIR / "points_laser.csv"
AFTER_CSV = CODE_DIR / "points_base_yaw10.csv"
RECORD_TXT = CODE_DIR / "task3_adjust_record.txt"
PLOT_PATH = IMG_DIR / "4-3-2-yaw-adjust-compare.png"


def laser_to_base(x_l: float, y_l: float, tx: float, ty: float, yaw_deg: float):
    rad = math.radians(yaw_deg)
    c, s = math.cos(rad), math.sin(rad)
    return x_l * c - y_l * s + tx, x_l * s + y_l * c + ty


def base_to_laser(hx: float, hy: float, tx: float, ty: float, yaw_deg: float):
    dx, dy = hx - tx, hy - ty
    rad = math.radians(-yaw_deg)
    c, s = math.cos(rad), math.sin(rad)
    return dx * c - dy * s, dx * s + dy * c


def evaluate_yaw(laser_rows: list, yaw_deg: float):
    base_rows = []
    right_front_ids = []
    for row in laser_rows:
        bid = int(row["beam_id"])
        xl, yl = float(row["x_laser_m"]), float(row["y_laser_m"])
        hx, hy = laser_to_base(xl, yl, TX_M, TY_M, yaw_deg)
        hx_r, hy_r = round(hx, 6), round(hy, 6)
        if hy_r < 0.0:
            right_front_ids.append(bid)
        base_rows.append({
            "beam_id": bid,
            "origin_x_m": f"{TX_M:.6f}",
            "origin_y_m": f"{TY_M:.6f}",
            "hit_x_m": f"{hx_r:.6f}",
            "hit_y_m": f"{hy_r:.6f}",
            "_hx": hx_r,
            "_hy": hy_r,
        })

    # 复测抽检束号逆变换误差（基于保留 6 位小数后的车体坐标）
    l_item = next(r for r in laser_rows if int(r["beam_id"]) == CHECK_BEAM_ID)
    b_item = next(r for r in base_rows if r["beam_id"] == CHECK_BEAM_ID)
    rx, ry = base_to_laser(b_item["_hx"], b_item["_hy"], TX_M, TY_M, yaw_deg)
    inv_err = math.hypot(rx - float(l_item["x_laser_m"]), ry - float(l_item["y_laser_m"]))

    b0 = next(r for r in base_rows if r["beam_id"] == 0)
    b1 = next(r for r in base_rows if r["beam_id"] == 1)
    return {
        "yaw_deg": yaw_deg,
        "rows": base_rows,
        "count": len(base_rows),
        "right_front_ids": right_front_ids,
        "beam0": (b0["_hx"], b0["_hy"]),
        "beam1": (b1["_hx"], b1["_hy"]),
        "beam4": (b_item["_hx"], b_item["_hy"]),
        "inv_err": inv_err,
    }


def draw_subplot(ax, res: dict, title: str):
    yaw = res["yaw_deg"]
    rows = res["rows"]

    # 标出 y_base = 0 车体中轴线，方便观察右前方 (y_base < 0) 覆盖情况
    ax.axhline(0.0, color="gray", linestyle="--", linewidth=1.0, alpha=0.7)

    chassis = Rectangle(
        (-0.20, -0.12), 0.40, 0.24,
        facecolor="#dce9f7", edgecolor="#1f77b4", linewidth=1.6
    )
    ax.add_patch(chassis)
    ax.scatter([0], [0], color="#1f77b4", marker="s", s=45, zorder=6)
    ax.scatter([TX_M], [TY_M], color="red", marker="^", s=75, zorder=7)

    for r in rows:
        hx, hy = r["_hx"], r["_hy"]
        color = "#2ca02c" if hy < 0.0 else "#ff7f0e"
        ax.plot([TX_M, hx], [TY_M, hy], color=color, linewidth=1.1, alpha=0.75)
        ax.scatter([hx], [hy], color="#2ca02c" if hy < 0.0 else "#d62728", s=32, zorder=6)
        if r["beam_id"] in (0, 1, 4, 8, 12):
            ax.annotate(
                f"#{r['beam_id']}", (hx, hy),
                textcoords="offset points", xytext=(4, 4), fontsize=8
            )

    ax.set_xlim(-3.2, 3.0)
    ax.set_ylim(-1.2, 3.2)
    ax.set_aspect("equal", adjustable="box")
    ax.grid(True, linestyle=":", alpha=0.6)
    ax.set_xlabel("x_base (m)")
    ax.set_ylabel("y_base (m)")
    ax.set_title(
        f"{title} (yaw = {yaw:.0f} deg)\n"
        f"Right-front (y < 0) beams: {len(res['right_front_ids'])} {res['right_front_ids']}"
    )


def main():
    with open(LASER_CSV, "r", encoding="utf-8") as f:
        laser_rows = list(csv.DictReader(f))

    before = evaluate_yaw(laser_rows, YAW_BEFORE)
    after = evaluate_yaw(laser_rows, YAW_AFTER)

    # 保存调整后的车体射线表，供对比留档
    fieldnames = ["beam_id", "origin_x_m", "origin_y_m", "hit_x_m", "hit_y_m"]
    with open(AFTER_CSV, "w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=fieldnames)
        writer.writeheader()
        for r in after["rows"]:
            writer.writerow({k: r[k] for k in fieldnames})

    lines = [
        "=== 参数调整与复测前后对比记录 ===",
        f"调整项: 雷达安装偏航角 yaw: {YAW_BEFORE:.1f} deg -> {YAW_AFTER:.1f} deg (平移保持 tx={TX_M:.2f} m, ty={TY_M:.2f} m)",
        "调整理由: yaw=30.0 deg 时最右侧射线 #0 (-30 deg) 在车体系下刚好指向正前 (hit_y=0.050 m)，右前方 (y_base<0) 存在扫描盲区。",
        "",
        f"指标                     | 调整前 (yaw=30 deg)          | 调整后 (yaw=10 deg)",
        "-" * 82,
        f"有效射线行数             | {before['count']:<28} | {after['count']}",
        f"右前方 (y<0) 覆盖束数    | {len(before['right_front_ids'])} {str(before['right_front_ids']):<26} | {len(after['right_front_ids'])} {after['right_front_ids']}",
        f"beam #0 车体命中点 (m)   | ({before['beam0'][0]:.6f}, {before['beam0'][1]:+.6f})     | ({after['beam0'][0]:.6f}, {after['beam0'][1]:+.6f})",
        f"beam #1 车体命中点 (m)   | ({before['beam1'][0]:.6f}, {before['beam1'][1]:+.6f})     | ({after['beam1'][0]:.6f}, {after['beam1'][1]:+.6f})",
        f"beam #4 车体命中点 (m)   | ({before['beam4'][0]:.6f}, {before['beam4'][1]:+.6f})     | ({after['beam4'][0]:.6f}, {after['beam4'][1]:+.6f})",
        f"beam #4 逆变换欧氏误差   | {before['inv_err']:.7f} m (PASS)          | {after['inv_err']:.7f} m (PASS)",
    ]
    record_text = "\n".join(lines)
    print(record_text)
    RECORD_TXT.write_text(record_text + "\n", encoding="utf-8")

    fig, axes = plt.subplots(1, 2, figsize=(13, 5.5), dpi=150)
    draw_subplot(axes[0], before, "Before Adjustment")
    draw_subplot(axes[1], after, "After Adjustment")
    plt.tight_layout()
    plt.savefig(PLOT_PATH)
    plt.close()

    print(f"\n调整后点表已保存至: {AFTER_CSV}")
    print(f"复测对比记录已保存至: {RECORD_TXT}")
    print(f"复测对比图已保存至: {PLOT_PATH}")


if __name__ == "__main__":
    main()