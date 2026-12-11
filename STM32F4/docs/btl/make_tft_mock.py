"""Vẽ minh hoạ hai trang TFT 160x128 từ chính các dòng UiPages_Format in ra trong ui_pages_test
(chạy Tools/run_host_tests.ps1). Không phải ảnh chụp kit; số liệu là dữ liệu mẫu của test.

    python make_tft_mock.py      # ghi so_do/png/TftPages.png
"""
from pathlib import Path

from PIL import Image, ImageDraw, ImageFont

PAGES = {
    "IMU": ["IMU  [1/2]", "Heading:   359.9 deg", "Roll:     -180.0 deg", "Pitch:      12.3 deg",
            "Calib: SYS 3  MAG 1"],
    "SYSTEM": ["BATTERY + SYSTEM  [2/2]", "Batt: 12.35 V  1.50 A", "Mode: AUTO", "Arm block: none",
               "Uptime: 100:02:03", "Heap free: 12 KB", "PE4 presses: 7"],
}
S = 3                       # phóng to 3 lần so với 160x128
W, H = 160 * S, 128 * S
font = ImageFont.truetype("consola.ttf", 6 * S * 10 // 6)   # ~6 px/ký tự như font 5x7 trên màn hình
frames = []
for lines in PAGES.values():
    im = Image.new("RGB", (W, H), "black")
    d = ImageDraw.Draw(im)
    for i, text in enumerate(lines):
        d.text((2 * S, (4 + i * 14) * S), text, fill=(255, 255, 0) if i == 0 else (255, 255, 255), font=font)
    frames.append(im)
gap, pad = 40, 12
out = Image.new("RGB", (2 * (W + 2 * pad) + gap, H + 2 * pad), "white")
for k, im in enumerate(frames):
    x = k * (W + 2 * pad + gap)
    ImageDraw.Draw(out).rectangle([x, 0, x + W + 2 * pad - 1, H + 2 * pad - 1], fill=(60, 60, 60))
    out.paste(im, (x + pad, pad))
dst = Path(__file__).resolve().parent / "so_do" / "png" / "TftPages.png"
out.save(dst)
print(dst, out.size)
