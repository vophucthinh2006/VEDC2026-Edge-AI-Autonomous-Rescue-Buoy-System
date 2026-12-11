#!/usr/bin/env bash
# Xuất mỗi trang của so_do_btl.drawio ra png/<Tên trang>.png (draw.io desktop, Windows).
cd "$(dirname "$0")"
D="${DRAWIO:-$LOCALAPPDATA/Programs/draw.io/draw.io.exe}"
mkdir -p png
names=(HeThong SoDoKhoi PhanLop GiaoTiepTask KhoiDong ControlTask TelemetryTask LoraTask LoraFSM ButtonTask UiTask Parser TaiSuDung)
for i in "${!names[@]}"; do
  "$D" -x -f png -p $((i+1)) -s 2 -b 10 -o "png/${names[$i]}.png" so_do_btl.drawio >/dev/null 2>&1
done
ls png
