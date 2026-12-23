import csv
import json
import math
from pathlib import Path
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle

# 雷达在 base_link 下的安装外参
TX_M = 0.15        # 安装平移 x（米）
TY_M = 0.05        # 安装平移 y（米）
YAW_DEG = 30.0     # 非零安装偏航角（度，逆时针为正）
CHECK_BEAM_ID = 4  # 选定用于逆变换反算核对的束号

CODE_DIR = Path(__file__).resolve().parent
IMG_DIR = CODE_DIR.parent / "img"
IMG_DIR.mkdir(parents=True, exist_ok=True)

LASER_CSV = CODE_DIR / "points_laser.csv"
BASE_CSV = CODE_DIR / "points_base.csv"
MOUNT_JSON = CODE_DIR / "mount_params.json"
CHECK_TXT = CODE_DIR / "task3_inverse_check.txt"
PLOT_PATH = IMG_DIR / "4-3-1-base-rays.png"


def laser_to_base(x_laser: float, y_laser: float, tx: float, ty: float, yaw_deg: float):
    """先旋转 (+yaw)，再平移 (+tx, +ty)，得到车体坐标系下的命中点。"""
    rad = math.radians(yaw_deg)
    c, s = math.cos(rad), math.sin(rad)
    hit_x = x_laser * c - y_laser * s + tx
    hit_y = x_laser * s + y_laser * c + ty
    return hit_x, hit_y


def base_to_laser(hit_x: float, hit_y: float, tx: float, ty: float, yaw_deg: float):
    """逆变换：先减安装平移，再按负偏航角 (-yaw) 旋转，还原雷达坐标。"""
    dx = hit_x - tx
    dy = hit_y - ty
    rad = math.radians(-yaw_deg)
    c, s = math.cos(rad), math.sin(rad)
    x_laser = dx * c - dy * s
    y_laser = dx * s + dy * c
    return x_laser, y_laser


def main():
    # 1. 保存安装参数文件，便于报告引用与复现
    mount_params = {
        "parent_frame": "base_link",
        "child_frame": "laser",
        "translation_m": {"x": TX_M, "y": TY_M},
        "yaw_deg": YAW_DEG,
    }
    with open(MOUNT_JSON, "w", encoding="utf-8") as f:
        json.dump(mount_params, f, indent=2)

    # 2. 读取任务 2 生成的 points_laser.csv
    with open(LASER_CSV, "r", encoding="utf-8") as f:
        laser_rows = list(csv.DictReader(f))

    # 3. 计算每束在 base_link 下的起点与命中点
    base_rows = []
    print(
        f"{'beam_id':>7} | {'origin_x':>9} | {'origin_y':>9} | "
        f"{'hit_x_m':>10} | {'hit_y_m':>10}"
    )
    print("-" * 58)

    for row in laser_rows:
        beam_id = int(row["beam_id"])
        x_l = float(row["x_laser_m"])
        y_l = float(row["y_laser_m"])
        hit_x, hit_y = laser_to_base(x_l, y_l, TX_M, TY_M, YAW_DEG)

        base_rows.append({
            "beam_id": beam_id,
            "origin_x_m": f"{TX_M:.6f}",
            "origin_y_m": f"{TY_M:.6f}",
            "hit_x_m": f"{hit_x:.6f}",
            "hit_y_m": f"{hit_y:.6f}",
        })
        print(
            f"{beam_id:>7} | {TX_M:>9.6f} | {TY_M:>9.6f} | "
            f"{hit_x:>10.6f} | {hit_y:>10.6f}"
        )

    # 4. 写入 points_base.csv（严格按任务书规定表头）
    fieldnames = ["beam_id", "origin_x_m", "origin_y_m", "hit_x_m", "hit_y_m"]
    with open(BASE_CSV, "w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=fieldnames)
        writer.writeheader()
        writer.writerows(base_rows)

    # 5. 重新读回两张点表，核对束号和行数完全一致
    with open(BASE_CSV, "r", encoding="utf-8") as f:
        reloaded_base = list(csv.DictReader(f))

    laser_ids = [int(r["beam_id"]) for r in laser_rows]
    base_ids = [int(r["beam_id"]) for r in reloaded_base]
    assert len(laser_rows) == len(reloaded_base), "两张点表行数不一致！"
    assert laser_ids == base_ids, "两张点表束号不一致！"

    # 6. 选取 CHECK_BEAM_ID 做逆变换反算核对
    l_item = next(r for r in laser_rows if int(r["beam_id"]) == CHECK_BEAM_ID)
    b_item = next(r for r in reloaded_base if int(r["beam_id"]) == CHECK_BEAM_ID)

    orig_x_l, orig_y_l = float(l_item["x_laser_m"]), float(l_item["y_laser_m"])
    hit_x_b, hit_y_b = float(b_item["hit_x_m"]), float(b_item["hit_y_m"])

    dx = hit_x_b - TX_M
    dy = hit_y_b - TY_M
    rec_x_l, rec_y_l = base_to_laser(hit_x_b, hit_y_b, TX_M, TY_M, YAW_DEG)

    err_x = abs(rec_x_l - orig_x_l)
    err_y = abs(rec_y_l - orig_y_l)
    err_dist = math.hypot(err_x, err_y)
    passed = err_dist <= 0.001

    record_lines = [
        "=== 任务 3 点表一致性与逆变换反算记录 ===",
        f"安装参数: tx = {TX_M:.3f} m, ty = {TY_M:.3f} m, yaw = {YAW_DEG:.1f} deg",
        f"点表一致性检查: points_laser.csv ({len(laser_rows)} 行) vs points_base.csv ({len(reloaded_base)} 行)",
        f"束号列表完全一致: {base_ids}",
        "",
        f"--- 反算抽检束号: beam_id = {CHECK_BEAM_ID} ---",
        f"1. 原始雷达点 (points_laser.csv): x_laser = {orig_x_l:.6f} m, y_laser = {orig_y_l:.6f} m",
        f"2. 车体命中点 (points_base.csv) : hit_x   = {hit_x_b:.6f} m, hit_y   = {hit_y_b:.6f} m",
        f"3. 先减安装平移: dx = {hit_x_b:.6f} - {TX_M:.6f} = {dx:.6f} m, dy = {hit_y_b:.6f} - {TY_M:.6f} = {dy:.6f} m",
        f"4. 再按 -{YAW_DEG:.1f} deg 旋转反算: x_rec = {rec_x_l:.6f} m, y_rec = {rec_y_l:.6f} m",
        f"5. 误差比较: |Δx| = {err_x:.7f} m, |Δy| = {err_y:.7f} m, 欧氏误差 = {err_dist:.7f} m",
        f"6. 核对结论 (要求 <= 0.001 m): {'PASS' if passed else 'FAIL'}",
    ]
    record_text = "\n".join(record_lines)
    print("\n" + record_text)
    CHECK_TXT.write_text(record_text + "\n", encoding="utf-8")

    # 7. 绘制 base_link 下的等比例射线图
    fig, ax = plt.subplots(figsize=(8, 6), dpi=150)

    chassis = Rectangle(
        (-0.20, -0.12), 0.40, 0.24,
        facecolor="#dce9f7", edgecolor="#1f77b4", linewidth=1.8,
        label="Robot Chassis (0.40 x 0.24 m)"
    )
    ax.add_patch(chassis)
    ax.scatter([0], [0], color="#1f77b4", marker="s", s=60, zorder=6, label="base_link Origin (0, 0)")

    ax.annotate("", xy=(0.55, 0), xytext=(0, 0), arrowprops=dict(arrowstyle="->", color="#1f77b4", lw=1.6))
    ax.text(0.57, -0.06, "+x_base", color="#1f77b4", fontsize=8.5, fontweight="bold")
    ax.annotate("", xy=(0, 0.55), xytext=(0, 0), arrowprops=dict(arrowstyle="->", color="#1f77b4", lw=1.6))
    ax.text(0.05, 0.53, "+y_base", color="#1f77b4", fontsize=8.5, fontweight="bold")

    ax.scatter([TX_M], [TY_M], color="red", marker="^", s=90, zorder=7,
               label=f"Laser Origin ({TX_M:.2f}, {TY_M:.2f}), yaw={YAW_DEG:.0f} deg")
    yaw_rad = math.radians(YAW_DEG)
    ax.annotate(
        "",
        xy=(TX_M + 0.55 * math.cos(yaw_rad), TY_M + 0.55 * math.sin(yaw_rad)),
        xytext=(TX_M, TY_M),
        arrowprops=dict(arrowstyle="->", color="red", lw=1.6),
    )

    hit_xs = [float(r["hit_x_m"]) for r in reloaded_base]
    hit_ys = [float(r["hit_y_m"]) for r in reloaded_base]

    for r in reloaded_base:
        hx, hy = float(r["hit_x_m"]), float(r["hit_y_m"])
        ax.plot([TX_M, hx], [TY_M, hy], color="#ff7f0e", linestyle="-", linewidth=1.0, alpha=0.65)
        ax.annotate(
            f"#{r['beam_id']}", (hx, hy),
            textcoords="offset points", xytext=(5, 4), fontsize=8, color="#333333"
        )

    ax.scatter(hit_xs, hit_ys, color="#d62728", s=38, zorder=6, label="Hit Points in base_link")

    ax.scatter(
        [hit_x_b], [hit_y_b],
        facecolors="none", edgecolors="#2ca02c", linewidths=2.2, s=140, zorder=8,
        label=f"Inverse-Check Beam #{CHECK_BEAM_ID}"
    )

    all_x = hit_xs + [0.0, TX_M]
    all_y = hit_ys + [0.0, TY_M]
    ax.set_xlim(min(all_x) - 0.5, max(all_x) + 0.6)
    ax.set_ylim(min(all_y) - 0.6, max(all_y) + 0.5)
    ax.set_aspect("equal", adjustable="box")
    ax.grid(True, linestyle=":", alpha=0.6)
    ax.set_xlabel("x_base (m)")
    ax.set_ylabel("y_base (m)")
    ax.set_title("base_link Frame: Transformed Laser Rays & Hit Points (Equal Aspect)")
    ax.legend(loc="lower left", fontsize=8)

    plt.tight_layout()
    plt.savefig(PLOT_PATH)
    plt.close()

    print(f"\n安装参数已保存至: {MOUNT_JSON}")
    print(f"车体射线表已保存至: {BASE_CSV}")
    print(f"反算核对记录已保存至: {CHECK_TXT}")
    print(f"车体射线图已保存至: {PLOT_PATH}")


if __name__ == "__main__":
    main()
