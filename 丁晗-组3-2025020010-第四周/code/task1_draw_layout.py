from pathlib import Path
import matplotlib.pyplot as plt

# 墙面参数（单位：米）
A = 2.0  # 前墙 x = 2.0 m
B = 1.5  # 左墙 y = 1.5 m

img_dir = Path(__file__).resolve().parent.parent / "img"
img_dir.mkdir(parents=True, exist_ok=True)
out_path = img_dir / "4-1-1-wall-layout.png"

fig, ax = plt.subplots(figsize=(7, 6), dpi=150)

# 绘制前墙 (x = A) 与左墙 (y = B)
ax.plot([A, A], [-1.2, B], color="#1f77b4", linewidth=3, label=f"Front Wall (x = {A:.1f} m)")
ax.plot([-1.5, A], [B, B], color="#2ca02c", linewidth=3, label=f"Left Wall (y = {B:.1f} m)")

# 标注墙角交点与雷达原点
ax.scatter([A], [B], color="black", s=50, zorder=5)
ax.text(A + 0.08, B + 0.08, f"Corner ({A:.1f}, {B:.1f})", fontsize=9)

ax.scatter([0], [0], color="red", marker="^", s=90, zorder=6, label="Laser Origin (0, 0)")

# 绘制雷达坐标轴方向 (+x 向前, +y 向左)
ax.annotate("", xy=(0.7, 0), xytext=(0, 0), arrowprops=dict(arrowstyle="->", color="red", lw=1.8))
ax.text(0.73, -0.05, "+x (Forward)", color="red", fontsize=9, fontweight="bold")
ax.annotate("", xy=(0, 0.7), xytext=(0, 0), arrowprops=dict(arrowstyle="->", color="red", lw=1.8))
ax.text(0.06, 0.68, "+y (Left)", color="red", fontsize=9, fontweight="bold")

# 标注墙距 a 和 b
ax.annotate("", xy=(A, -0.55), xytext=(0, -0.55), arrowprops=dict(arrowstyle="<->", color="#1f77b4", lw=1.5))
ax.text(A / 2, -0.75, f"a = {A:.1f} m", color="#1f77b4", ha="center", fontsize=10, fontweight="bold")

ax.annotate("", xy=(-0.55, B), xytext=(-0.55, 0), arrowprops=dict(arrowstyle="<->", color="#2ca02c", lw=1.5))
ax.text(-0.98, B / 2, f"b = {B:.1f} m", color="#2ca02c", va="center", fontsize=10, fontweight="bold")

# 辅助参考线
ax.axhline(0, color="gray", linestyle="--", linewidth=0.8, alpha=0.5)
ax.axvline(0, color="gray", linestyle="--", linewidth=0.8, alpha=0.5)

ax.set_xlim(-1.6, 2.8)
ax.set_ylim(-1.3, 2.1)
ax.set_aspect("equal", adjustable="box")
ax.grid(True, linestyle=":", alpha=0.6)
ax.set_xlabel("x_laser (m)")
ax.set_ylabel("y_laser (m)")
ax.set_title("Top-Down Layout: Orthogonal Walls & Laser Frame")
ax.legend(loc="lower left", fontsize=8.5)

plt.tight_layout()
plt.savefig(out_path)
plt.close()
print(f"尺寸图已保存至: {out_path}")