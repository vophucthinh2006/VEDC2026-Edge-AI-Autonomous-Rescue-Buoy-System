# VEDC2026-Edge-AI-Autonomous-Rescue-Buoy-System

Phao cứu hộ tự hành RedgeSCUE: Raspberry Pi (nhận diện người, né vật cản, máy trạng thái nhiệm vụ) +
STM32F407 (giữ hướng, an toàn, LoRa). Chương trình Pi `Rasp_Pi/main.py`, firmware `STM32F4/`.

```
camera + LiDAR ─► Pi ─ $NAV/$HBT ─► STM32F407 ─► motor, bánh lái
                                         └─ LoRa ─► trạm bờ ESP32 ─► dashboard
```

## Lệnh `boat`

Từ thư mục gốc, trên Windows:

```
boat stm32 <build|flash|deploy|run|test> [tham số]
```

| Lệnh | Việc |
|---|---|
| `boat stm32 build` | build firmware STM32F4; thêm `Release`, `clean` như `build.bat` |
| `boat stm32 flash` | nạp firmware qua ST-LINK |
| `boat stm32 deploy` | chép `Rasp_Pi/` lên Pi qua SSH; từ đó trên Pi chỉ cần `./run.sh` |
| `boat stm32 run --viewer` | chạy chương trình Pi qua SSH; tham số phía sau chuyển cho `run.sh` |
| `boat stm32 test` | unit test của Pi và test firmware trên máy tính |

`boat` chỉ gọi lại script của từng thư mục: vào `STM32F4\` chạy `build.bat`, `flash.bat` vẫn như cũ.

Địa chỉ Pi: chép `boat.local.example.cmd` thành `boat.local.cmd` (không commit) rồi sửa `PI_HOST`,
`PI_DIR`. Nên cài khóa SSH để không phải gõ mật khẩu mỗi lần.

## Thử từng chức năng và chạy toàn bộ

`scripts\stm32\test_*.bat` thử từng chức năng (IMU, pin, LoRa, trạm, dashboard, Pi ↔ F407, loa, camera, LiDAR,
đèn, motor), `scripts\stm32\test_host.bat` mọi test trên máy tính, `scripts\stm32\test_sim.bat` cả nhiệm vụ trong
giả lập, `scripts\stm32\run_all.bat` nạp và chạy cả hệ thống. Máy trạng thái của phao, bảng chức năng → file
test: [docs/stm32-system.md](docs/stm32-system.md).

## Giả lập

`sim/run_boat.sh`: Gazebo với phao, `Rasp_Pi/main.py` lái phao qua bo STM32F407 mô phỏng (chạy chính mã C
của firmware). Xem `sim/README.md`.

## Thư mục

| Thư mục | Nội dung |
|---|---|
| `Rasp_Pi/` | code Pi; cấu hình chung `config/settings.yaml`, phần riêng `config/boat_stm32.yaml` |
| `STM32F4/` | firmware STM32F407 |
| `sim/` | giả lập Gazebo |
| `esp32-lora-station/` | trạm bờ ESP32, Cloudflare Worker, dashboard |
| `Phao_2/` | phao 2: camera, LoRa, GPS trên Pi 4 + STM32F103 (không điều khiển thuyền) |
| `docs/` | tài liệu hệ thống, giao thức, thử ở hồ |
| `papers/` | bài báo nguồn của các thuật toán né vật cản |
