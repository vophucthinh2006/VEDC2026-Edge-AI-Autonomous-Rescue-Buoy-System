# RedgeSCUE Raspberry Pi runtime

## Cài đặt trên Raspberry Pi 4

```bash
cd Rasp_Pi
python3 -m venv .venv
. .venv/bin/activate
pip install -r requirements.txt
python3 main.py --no-camera
```

## Cài đặt trên Raspberry Pi 5

Cùng thư mục `Rasp_Pi` và cùng `main.py` với Pi 4 và mô phỏng; Pi 5 chỉ khác thư viện và cổng.

```bash
cd Rasp_Pi
python3 -m venv .venv
. .venv/bin/activate
pip install -r requirements-pi5.txt      # Python 3.13: numpy 2, ai-edge-litert thay tflite-runtime
python3 run_pi5.py                       # cả hệ thống: boat_stm32.yaml + config/pi5_system.yaml
python3 run_pi5.py --buoy-test           # một phao, không lộ trình, không LiDAR: + config/pi5_buoy_test.yaml
```

- **Từ PC như Pi 4:** `scripts\stm32\run_all.bat`, `demo_stand.bat`... vẫn dùng được: trên Pi 5, `run.sh stm32` tự thêm
  `config/pi5_system.yaml` sau `boat_stm32.yaml`. Lần đầu tạo `.venv` trên Pi bằng `requirements-pi5.txt` (bước trên).
- **Cổng:** STM32F407 và LD14 qua USB-to-TTL, gọi theo ổ cắm (`/dev/serial/by-path/...`) trong
  `config/pi5_system.yaml`. Cắm sang ổ khác thì tên đổi: `tools/port_probe.py` in ra tên mới, đặt vào một
  `--overlay` của mình (`--overlay` sau cùng thắng).
- **UART GPIO14/15 thay cho USB:** trên Pi 5, `/dev/serial0` là cổng debug riêng, không phải GPIO14/15. Bật UART
  phần cứng, tắt login shell trong `raspi-config`, rồi dùng `/dev/ttyAMA0` (LD14: `/dev/ttyAMA1`).
- **Chạy khi bật máy:** `systemd/redgescue-buoy-test.service` (service của user, hướng dẫn ở đầu file).

Model nhận diện là **model edge của đội** (`../YOLO_Movenet/weights`, chọn bằng `camera.model: yolo_movenet`),
nối vào `modules/edge_model.py`:

- **YOLOv8n** (`yolov8n_640_int8.tflite`: int8 bên trong, vào/ra float), đầu vào 640 × 640, hai lớp `person` / `boat`.
  Trên Pi 4 khoảng 0.8 s một khung (bản 320 px trước đó: 0.24 s) nhưng tìm được người nhỏ và ở xa tốt hơn. Điểm số
  luôn ra 0.50, nên `camera.confidence_threshold` chỉ tách có / không có người.
  Người có khung nằm phần lớn trong khung thuyền (`camera.on_boat_overlap`) là người **trên thuyền**: mức `SAFE`,
  vẫn được báo về bờ một lần nhưng không bao giờ bị bám theo.
- **MoveNet Lightning** đọc tư thế từng người còn lại (tối đa `camera.max_poses`). Hông, gối, cổ chân có điểm trung
  bình dưới `camera.water_lower_body_score` thì người đó **dưới nước** (`IN WATER` trên viewer, khung xương đỏ).
- Hướng, khoảng cách, xác nhận và quét camera giữ nguyên như trước: chỉ phần "thấy người ở đâu trong khung hình" đổi.

Model cũ **SSD MobileNet v1 COCO (quantized)** vẫn dùng được với `camera.model: ssd` và
`camera.model_path: models/detect.tflite` (lớp `person` là lớp số 0). Nguồn gốc, nếu cần tải lại:

```bash
mkdir -p models && cd models
curl -LO https://storage.googleapis.com/download.tensorflow.org/models/tflite/coco_ssd_mobilenet_v1_1.0_quant_2018_06_29.zip
unzip coco_ssd_mobilenet_v1_1.0_quant_2018_06_29.zip && cd ..
```

Cả hai model chạy bằng TFLite. Trên Pi dùng `tflite-runtime`; trên
Python 3.12 (giả lập trong WSL) thư viện này không có bản cài, `ai_vision.py` tự chuyển sang
`ai-edge-litert` (`pip install ai-edge-litert`).

Sau khi có model, bỏ `--no-camera` để bật AI. Chạy lần đầu trên giá treo, không nối motor; STM32 phải có watchdog `NAV` TTL trước khi thử nước.

## Chương trình chính

`main.py` lái phao qua STM32F407 (giao thức `$NAV/$IMU` qua UART): Pi tự điều hướng và tránh vật cản, ra
lệnh hướng + tốc độ liên tục. `run.sh` bật `.venv` nếu có và kiểm tra cổng trước khi chạy; tham số phía sau
được chuyển nguyên cho `main.py`:

```bash
./run.sh stm32 --no-lidar
./run.sh --viewer
```

Cấu hình chung nằm ở `config/settings.yaml`; phần riêng của phao ở `config/boat_stm32.yaml`, `run.sh` tự nạp.

`main.py` luôn ghi: mỗi vòng AUTO (10 lần/s) một dòng vào `logs/nav_<ngày>_<giờ>.csv` (thêm lệnh `$NAV` và
waypoint đang tới), giữ `logging.keep_runs` lần chạy; `tools/lake_report.py` đọc nó ra báo cáo lái
([docs/lake-test.md](../docs/lake-test.md)).

### Bản STM32 (`main.py`)

Pi + STM32F407, **không có tay điều khiển**: phao chỉ chạy lộ trình admin gửi từ dashboard qua LoRa
([docs/lora-route-downlink.md](../docs/lora-route-downlink.md)). Pi gửi hướng và tốc độ (`$NAV`), nhịp sống
(`$HBT`), góc camera (`$CAM`) và báo người (`$TXD,VICTIM_FOUND`); STM32 giữ hướng bằng PID và đưa báo cáo vào
khung LoRa cho trạm bờ và dashboard. Đèn và relay chỉ do dashboard bật, Pi không đụng tới (`$SOS` không dùng).

**Trạng thái** (`modules/mission.py`, hiện trên viewer và trong log):

| Trạng thái | Phao làm gì | Chuyển sang |
|---|---|---|
| `IDLE` | đứng yên (chưa có lộ trình, nhận lộ trình rỗng, hoặc đã đi hết), camera nhìn thẳng | `PATROL` khi có lộ trình |
| `PATROL` | đi lần lượt các waypoint, né vật cản (BAPF), camera quét ±45° | `FOLLOW` khi xác nhận được người; `RETURN` khi mất liên lạc bờ |
| `FOLLOW` | tới người có mức rủi ro cao nhất (cùng mức thì người gần nhất), dừng cách `target_standoff_m` | `PATROL` khi người đó nhấn nút xác nhận (đã lấy phao/đồ, Pi bỏ qua người này `follow.ignore_s` giây) hoặc mất dấu `follow.lost_s` giây; `RETURN` khi mất liên lạc bờ |
| `RETURN` | về nhà, không bám người nhưng vẫn phát hiện và báo người | `HOME_HOLD` khi cách nhà dưới `return.arrive_radius_m` |
| `HOME_HOLD` | đứng yên ở nhà | — |

Khi liên lạc bờ trở lại, `RETURN` / `HOME_HOLD` quay về `PATROL` **đúng waypoint đang đi dở** (hoặc `IDLE` nếu
không còn lộ trình). Bộ an toàn (`modules/safety.py`: IMU, lật, GPS, geofence, LiDAR) luôn đứng trên mọi trạng thái.

- **Mất liên lạc bờ**: F407 báo trong `$LNK` (không nghe trạm 60 s thì `shore_ok` = 0). **Nhà** là vị trí GPS của
  trạm bờ (cũng trong `$LNK`); trạm nằm ngoài geofence thì nhà được kéo vào trong hàng rào `return.fence_margin_m`
  mét. Chưa từng nhận vị trí trạm thì nhà là chỗ phao đứng khi nhận lộ trình hiện tại.
- **Mức rủi ro** (`modules/edge_model.py`, ngưỡng ở `camera.risk`): người trên thuyền `SAFE` (xanh lá, không bao giờ
  bám theo); thấy phần thân dưới `MEDIUM` (vàng); dưới nước `HIGH` (cam); dưới nước có dấu hiệu đuối nước
  `CRITICAL` (đỏ): hai cổ tay cao hơn vai, hoặc chỉ còn thấy đầu (không thấy vai). Người ngoài `camera.max_poses`
  người gần nhất không được đọc tư thế nên tính `MEDIUM`.
- **Báo về bờ** `$TXD,seq,VICTIM_FOUND,lat,lon,conf,risk` (`risk` 0..3; `lat,lon` = 0,0 khi chưa có GPS fix):
  mỗi người khi được xác nhận lần đầu (cả người `SAFE`; cùng vị trí ước tính trong 5 m thì không báo lại); khi
  đang bám mà mức rủi ro của người đó đổi (thấy 2 lần liên tiếp); và mỗi `follow.report_every_s` (20 s) nếu vị
  trí ước tính của người đó đã dịch hơn 3 m.
- **Loa**: "phao cứu hộ" (`sounds/rescue_boat.wav`) mỗi `audio.periodic_s` (100 s), lần đầu ngay khi chạy; nhấn nút
  xác nhận thì phát `supplies_confirmed` (không chen tiếng định kỳ vào lúc đó).

Muốn chạy / dừng phao: xem `STM32F4/README.md` mục 13. Trên giá (`config/bench_demo.yaml`,
`follow.only_on_route: false`) phao bám người cả khi chưa có lộ trình.

LiDAR chọn bằng `serial.lidar_model` (`lds008`, `ld14`, `none`) hoặc `--no-lidar`. Với
`vehicle.lidar_required: false`, mất cổng LiDAR chỉ ghi cảnh báo và chạy tiếp, không né vật cản.
Module LDS-008 không có datasheet: `modules/lidar_lds008.py` viết theo model cùng họ LDS-006. Trước khi
tin bộ giải mã, ghi dữ liệu thô từ module thật:

```bash
python3 tools/lidar_capture.py        # /dev/ttyAMA3 @ 115200, 5 giây, ghi lidar_capture.bin
```

Nếu `valid packets` ra 0 điểm thì giao thức khác giả định, cần viết lại bộ giải mã theo file ghi được.
Sau đó chỉnh `vehicle.lidar_yaw_offset_deg` và `vehicle.lidar_anticlockwise` cho đúng hướng mũi phao.

`main.py` đọc LiDAR qua `modules/lidar_serial.py` và gom điểm thành cụm cho trường thế của Pi.

## Kết nối

Phao STM32 (`config/boat_stm32.yaml`), gọi cổng theo **ổ USB** (`/dev/serial/by-path/...`), không theo
`/dev/ttyUSBn` vì số này đổi giữa các lần khởi động; `tools/port_probe.py` cho biết tên sau khi cắm lại:

- STM32F407: UART4 qua mạch USB-to-TTL ở ổ `usb-0:1.2`, 115200 8N1.
- LiDAR LD14: mạch USB-to-TTL ở ổ `usb-0:1.1`, 115200 8N1 (LD14P: 230400, đặt `serial.lidar_baud`).
- Camera: ổ `usb-0:1.3` (trên Pi 4 8 GB chỉ ổ này chạy ổn định webcam), gọi theo số serial `/dev/v4l/by-id/...`.
- Hiệu chuẩn `vehicle.lidar_yaw_offset_deg` để góc 0 của LD14 đúng hướng mũi phao.

`settings.yaml` vẫn để mặc định cũ (`/dev/serial0` GPIO14/15 cho STM32, `/dev/ttyAMA3` cho LiDAR với
`dtoverlay=uart3`) cho cách nối dây qua UART của Pi.

Giao thức với F407 ở `STM32F4/README.md` mục 11. Pi đọc thêm:

- `$LNK,seq,shore_ok,heard_ago_s,home_valid,home_lat,home_lon[,hold[,ret]]` mỗi giây (`ret` 1: admin gọi về bờ, đi tới
  điểm đỗ và giữ ở đó; `$FOL` và `$LDR` cho đội hình: [docs/fleet-control.md](../docs/fleet-control.md)): `shore_ok` 0/1, `heard_ago_s` số giây từ
  lần cuối nghe trạm bờ (-1: chưa nghe), `home_valid` 0/1 và vị trí trạm (6 chữ số thập phân, có thể để trống khi
  `home_valid` = 0). Firmware chưa có `$LNK`: Pi coi liên lạc bờ luôn tốt và không có nhà.
- `$SYS` trường thứ 9 `battery_pct` (0..100, -1 không rõ); trường 1 `battery` là volt.
- `$SKP,seq,lat,lon`: một người tàu khác đã nhận (hoặc đã được cứu). Trong `follow.claim_ttl_s`, người cách điểm đó
  dưới `follow.claim_radius_m` không được theo, không được báo; đang theo thì rời đi
  ([docs/victim-claim.md](../docs/victim-claim.md)).

## Hành vi phát hiện người

Mỗi người có hướng (camera + góc servo), khoảng cách (chiều cao khung, `camera.distance_source`) và mức rủi ro.
Pi bám theo người có rủi ro cao nhất, không bao giờ bám người trên thuyền, và báo về bờ
`TXD,VICTIM_FOUND,lat,lon,confidence,risk` (không gửi ảnh) như mô tả ở mục Bản STM32.

## Kiểm tra nhanh

```bash
python3 -m unittest discover -s tests -v
python3 -m py_compile main.py modules/*.py utils/*.py
```
