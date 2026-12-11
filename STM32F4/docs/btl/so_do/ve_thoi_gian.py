"""Vẽ sơ đồ thời gian các task FreeRTOS quanh mốc 100 ms -> png/ThoiGianTask.png.

    python ve_thoi_gian.py
Độ dài mỗi lần chạy là minh hoạ; thứ tự chạy theo ưu tiên và mutex đúng như firmware.
"""
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle

plt.rcParams["font.family"] = ["Arial", "DejaVu Sans"]

T0, T1 = 98, 111
# (tên, màu nền, màu viền), từ ưu tiên cao xuống thấp
ROWS = [("controlTask", "#F4B6B2", "#B85450"),
        ("loraTask", "#B9D3F0", "#4A78B0"),
        ("telemetryTask", "#BFE3B4", "#5E9E4E"),
        ("buttonTask", "#FBE3A1", "#C9A227"),
        ("uiTask", "#D9C6E6", "#8662A3"),
        ("Idle", "#E9E9E9", "#9A9A9A")]
RUNS = {   # (bắt đầu, kết thúc) ms
    "controlTask": [(100, 101), (110, 111)],
    "loraTask": [(98, 98.2), (99, 99.2), (101, 101.2), (103, 103.2)] + [(t, t + 0.2) for t in range(104, 110)],
    "telemetryTask": [(101.2, 102), (102, 103)],     # 102..103: chạy nốt với ưu tiên kế thừa
    "buttonTask": [(103.2, 103.5)],
    "uiTask": [(103.5, 104), (104.2, 105), (105.2, 106), (106.2, 107), (107.2, 107.8)],
}


def idle_gaps(runs):
    busy = sorted(r for v in runs.values() for r in v)
    gaps, t = [], T0
    for a, b in busy:
        if a - t > 1e-6:
            gaps.append((t, a))
        t = max(t, b)
    if T1 - t > 1e-6:
        gaps.append((t, T1))
    return gaps


def main():
    runs = dict(RUNS, Idle=idle_gaps(RUNS))
    assert all(b > a for v in runs.values() for a, b in v)
    fig, ax = plt.subplots(figsize=(8.2, 4.2), dpi=260)   # khổ nhỏ để chữ không bị co nhiều khi chèn rộng 16 cm
    H = 0.62
    y = {name: len(ROWS) - 1 - i for i, (name, *_) in enumerate(ROWS)}

    for name, fill, edge in ROWS:
        ax.axhspan(y[name] - 0.5, y[name] + 0.5, color="#FAFAFA" if y[name] % 2 else "white", zorder=0)
        for k, (a, b) in enumerate(runs[name]):
            inherited = name == "telemetryTask" and k == 1
            ax.add_patch(Rectangle((a, y[name] - H / 2), b - a, H, facecolor=fill, edgecolor=edge, lw=1.2,
                                   hatch="///" if inherited else None, zorder=3))

    # loraTask thức lúc 102 ms nhưng telemetryTask đang giữ mutex
    ly = y["loraTask"]
    ax.add_patch(Rectangle((102, ly - H / 2), 1, H, facecolor="none", edgecolor="#4A78B0", lw=1.2, ls="--", zorder=3))
    ax.text(102.5, ly, "chờ\nmutex", ha="center", va="center", fontsize=8, color="#2F4F7F", linespacing=1.0,
            zorder=4)
    ax.annotate("giữ mutex, chạy nốt với\nưu tiên của loraTask", xy=(102.6, y["telemetryTask"]),
                xytext=(104.3, y["telemetryTask"]), va="center", fontsize=9.5,
                arrowprops=dict(arrowstyle="->", color="#444444", lw=1), zorder=5)
    ax.annotate("", xy=(103.75, y["uiTask"] + H / 2), xytext=(103.35, y["buttonTask"] - H / 2),
                arrowprops=dict(arrowstyle="->", color="#8662A3", lw=1.4, ls="--"), zorder=5)
    ax.text(103.75, y["buttonTask"] + 0.05, "nhận lần bấm PA0, gửi uiQueue", va="center", fontsize=9.5, zorder=5)
    ax.text(105.9, y["uiTask"] + 0.47, "đổi trang, vẽ màn hình", ha="center", va="bottom", fontsize=9.5, zorder=5)

    for t, label in ((100, "mốc 10 ms và 100 ms"), (110, "mốc 10 ms")):
        ax.axvline(t, color="#B85450", lw=1.4, ls="--", zorder=2)
        ax.text(t, len(ROWS) - 0.35, label, ha="center", va="bottom", fontsize=10, fontweight="bold", color="#8A2F2A")

    ax.set_xlim(T0, T1)
    ax.set_ylim(-0.6, len(ROWS) - 0.4)
    ax.set_xticks(range(T0, T1 + 1))
    ax.set_yticks([y[n] for n, *_ in ROWS])
    ax.set_yticklabels([n for n, *_ in ROWS], fontsize=10.5)
    ax.set_xlabel("Thời gian (ms)", fontsize=10.5)
    ax.grid(axis="x", color="#DDDDDD", lw=0.8, zorder=1)
    ax.tick_params(axis="y", length=0)
    for side in ("top", "right", "left"):
        ax.spines[side].set_visible(False)
    fig.tight_layout()
    out = Path(__file__).with_name("png") / "ThoiGianTask.png"
    fig.savefig(out, bbox_inches="tight", facecolor="white")
    print(out)


if __name__ == "__main__":
    main()
