import copy
import json
import math
from pathlib import Path

BASE_DIR = Path(__file__).resolve().parent
ORIG_PATH = BASE_DIR / "scan.json"
ABNORMAL_PATH = BASE_DIR / "scan_abnormal.json"
REPORT_PATH = BASE_DIR / "task1_filter_record.txt"


def filter_scan(scan_data: dict):
    """逐束过滤测距值，严格保留原始 beam_id，两个量程端点均有效。"""
    angle_min = scan_data["angle_min_deg"]
    angle_inc = scan_data["angle_increment_deg"]
    r_min = scan_data["range_min_m"]
    r_max = scan_data["range_max_m"]
    ranges = scan_data["ranges_m"]

    valid_beams = []
    rejected_beams = []

    for beam_id, r in enumerate(ranges):
        angle_deg = angle_min + beam_id * angle_inc

        if r is None:
            rejected_beams.append((beam_id, angle_deg, "null", "缺测 (null)"))
        elif isinstance(r, bool) or not isinstance(r, (int, float)):
            rejected_beams.append((beam_id, angle_deg, str(r), "非数值类型"))
        elif not math.isfinite(r):
            rejected_beams.append((beam_id, angle_deg, str(r), "非有限值 (NaN/Inf)"))
        elif r < r_min:
            rejected_beams.append((beam_id, angle_deg, f"{r:.6f}", f"小于最小量程 (< {r_min} m)"))
        elif r > r_max:
            rejected_beams.append((beam_id, angle_deg, f"{r:.6f}", f"超出最大量程 (> {r_max} m)"))
        else:
            # r_min <= r <= r_max，两端点均视为有效
            valid_beams.append((beam_id, angle_deg, r))

    return valid_beams, rejected_beams


def format_result(title: str, valid_beams: list, rejected_beams: list) -> str:
    lines = [f"=== {title} ==="]
    valid_ids = [item[0] for item in valid_beams]
    lines.append(f"有效束数: {len(valid_beams)} | 有效束号(保留原编号): {valid_ids}")
    lines.append("剔除记录:")
    if not rejected_beams:
        lines.append("  无剔除")
    else:
        for beam_id, angle_deg, val_str, reason in rejected_beams:
            lines.append(
                f"  - beam_id={beam_id:>2}, angle={angle_deg:>5.1f}°, "
                f"raw={val_str:>10} -> 剔除原因: {reason}"
            )
    return "\n".join(lines)


def main():
    with open(ORIG_PATH, "r", encoding="utf-8") as f:
        orig_scan = json.load(f)

    # 构造异常副本：在保留原始异常(13号超量程、14号null)基础上，人为注入典型异常与端点值
    abnormal_scan = copy.deepcopy(orig_scan)
    abnormal_scan["ranges_m"][1] = None   # 注入缺测 (-15°)
    abnormal_scan["ranges_m"][4] = 0.12   # 注入低于最小量程 0.2m (30°)
    abnormal_scan["ranges_m"][10] = 4.85  # 注入超出最大量程 4.0m (120°)
    abnormal_scan["ranges_m"][11] = 4.0   # 注入最大量程端点值 4.0m (135°)，验证端点有效

    with open(ABNORMAL_PATH, "w", encoding="utf-8") as f:
        json.dump(abnormal_scan, f, indent=2, allow_nan=False)

    # 分别对原始文件与异常副本执行过滤
    orig_valid, orig_rejected = filter_scan(orig_scan)
    abn_valid, abn_rejected = filter_scan(abnormal_scan)

    report_text = "\n\n".join([
        format_result("第一次过滤：原始 scan.json", orig_valid, orig_rejected),
        format_result("第二次过滤：异常副本 scan_abnormal.json", abn_valid, abn_rejected),
    ])

    print(report_text)
    REPORT_PATH.write_text(report_text + "\n", encoding="utf-8")
    print(f"\n异常副本已保存至: {ABNORMAL_PATH}")
    print(f"两次过滤记录已保存至: {REPORT_PATH}")


if __name__ == "__main__":
    main()