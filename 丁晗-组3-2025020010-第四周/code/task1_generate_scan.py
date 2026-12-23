import json
import math
from pathlib import Path

# 墙面与激光雷达参数
A = 2.0                 # 前墙 x = 2.0 m
B = 1.5                 # 左墙 y = 1.5 m
FRAME_ID = "laser"
ANGLE_MIN_DEG = -30.0   # 首束角（度）
ANGLE_INC_DEG = 15.0    # 固定角间隔（度）
NUM_BEAMS = 15          # 束数：0 ~ 14，对应 -30° ~ 180°
RANGE_MIN_M = 0.2       # 最小有效量程（米）
RANGE_MAX_M = 4.0       # 最大有效量程（米）
EPS = 1e-9              # 判定三角函数“远离零”的阈值

ranges_m = []

print(f"{'beam_id':>7} | {'angle_deg':>9} | {'range_m':>10} | {'hit_wall'}")
print("-" * 46)

for i in range(NUM_BEAMS):
    angle_deg = ANGLE_MIN_DEG + i * ANGLE_INC_DEG
    rad = math.radians(angle_deg)
    c = math.cos(rad)
    s = math.sin(rad)

    candidates = []
    if c > EPS:
        candidates.append((A / c, "front_wall"))
    if s > EPS:
        candidates.append((B / s, "left_wall"))

    if candidates:
        min_dist, wall_name = min(candidates, key=lambda item: item[0])
        dist_val = round(min_dist, 6)
    else:
        dist_val = None
        wall_name = "none (null)"

    ranges_m.append(dist_val)
    dist_str = f"{dist_val:.6f}" if dist_val is not None else "null"
    print(f"{i:>7} | {angle_deg:>9.1f} | {dist_str:>10} | {wall_name}")

scan_data = {
    "frame_id": FRAME_ID,
    "angle_min_deg": ANGLE_MIN_DEG,
    "angle_increment_deg": ANGLE_INC_DEG,
    "range_min_m": RANGE_MIN_M,
    "range_max_m": RANGE_MAX_M,
    "ranges_m": ranges_m,
}

out_path = Path(__file__).resolve().parent / "scan.json"
with open(out_path, "w", encoding="utf-8") as f:
    json.dump(scan_data, f, indent=2, allow_nan=False)

print(f"\n原始扫描文件已生成: {out_path}")