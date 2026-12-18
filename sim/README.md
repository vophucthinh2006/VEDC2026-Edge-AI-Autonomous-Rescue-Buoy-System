# Giả lập 3D phao cứu hộ — Gazebo + Pi + STM32F407

Phao chạy trong **Gazebo Harmonic** (mặt nước có sóng, lực nổi, chân vịt). `Rasp_Pi/main.py` chạy y như trên phao và
lái phao qua một **STM32F407 ảo** (`tools/stm32_board_sim.py`) sau cổng nối tiếp ảo; bo ảo chạy chính mã C của
firmware (PID giữ hướng, camera, lộ trình, liên lạc trạm bờ) qua ctypes. Trạm bờ ESP32 cũng có bản ảo
(`tools/shore_station_sim.py`) trên đường LoRa ảo.

```
WSL Ubuntu 24.04
┌───────────────┐ UART ảo ┌─────────────────────┐ LoRa ảo ┌──────────────────────┐ HTTP ┌────────┐
│ Rasp_Pi/      │◄───────►│ stm32_board_sim.py  │◄───────►│ shore_station_sim.py │─────►│ Worker │
│ main.py       │         │ (C firmware F407)   │         │ (C firmware ESP32)   │      └────────┘
└──────┬────────┘         └─────────┬───────────┘         └──────────────────────┘
       │ camera, LiDAR (LD14 ảo)    │ lực đẩy, góc pod, góc camera
       └────────────────────────────┴──► Gazebo: sóng + vedc_buoy
```

Mã nguồn bên thứ ba nằm ở `~/vedc_sim` trong WSL (không đưa vào repo): `asv_wave_sim` (sóng và thủy động lực học).

## Cài đặt (một lần)

```bash
wsl -d Ubuntu-24.04 -- bash /mnt/d/EMBEDDED/Competition/TKDT_2026/VEDC_2026/sim/install_deps.sh
wsl -d Ubuntu-24.04 -- bash /mnt/d/EMBEDDED/Competition/TKDT_2026/VEDC_2026/sim/build.sh
```

- `install_deps.sh` cần sudo: CGAL, FFTW, colcon, và môi trường Python `~/venv-ardupilot` (tên cũ, giữ để máy đã
  cài không phải làm lại) có `ai-edge-litert` cho bộ nhận diện.
- `build.sh` không cần sudo: plugin sóng.
- Gazebo Harmonic có sẵn từ ROS 2 Jazzy, không cài riêng.
- `.wslconfig` phải có `networkingMode=mirrored` để Windows thấy `127.0.0.1` của WSL.

## Chạy

```bash
wsl -d Ubuntu-24.04 -- bash /mnt/d/EMBEDDED/Competition/TKDT_2026/VEDC_2026/sim/run_boat.sh --start=26,4,90
```

| Tùy chọn | Tác dụng |
|---|---|
| `--headless` | Gazebo không mở cửa sổ (máy yếu, hoặc kiểm thử tự động) |
| `--start=đông,bắc,hướng` | đặt phao cách gốc bao nhiêu mét, mũi quay về hướng nào (độ la bàn) trước khi chạy. Ở cảnh hồ, `26,4,90` là cách người 7 m, người lệch 34° bên trái mũi |
| `--world=lake\|flood\|village\|central\|two` | cảnh (mặc định hồ); xem đầu `run_boat.sh` |
| `HOME_LOCATION=lat,lon,alt,hướng` | đổi điểm xuất phát. Mặc định giữa **Hồ đá 01, Làng Đại học ĐHQG-HCM** `10.883438,106.796019,10,90` |
| `STM32_PI_ARGS="..."`, `STM32_SIM_ARGS="..."` | thêm tùy chọn cho `main.py` / cho bo ảo (`--gps-fix`, `--rear-thrust-n`) |

Không có lộ trình (file `mission.file`, `--mission`, hoặc gửi từ dashboard, xem dưới) thì phao đứng yên, camera quét.

| Trên phao | Thế chỗ trong giả lập |
|---|---|
| STM32F407 | `tools/stm32_board_sim.py`: giao thức `uart_protocol.c` (checksum, NAV TTL, HBT 500 ms, kiểm `seq`), PID `heading_controller.c` và `Heading_Mix` (bánh lái + chênh ga hai motor sau), ga = tốc độ / 1 m/s tối đa 0.5, ramp ESC 2/s, motor trước tắt ở AUTO. Gửi `$IMU`, `$GPS`, `$SYS` 10 Hz từ odometry Gazebo, `$ACK` cho mỗi `$TXD`, `$CAM` → khớp camera |
| BNO055, GPS | tư thế và vị trí phao trong Gazebo; GPS = `HOME_LOCATION` + độ dời |
| LiDAR LD14 | `tools/ld14_emulator.py` (`VEDC_LIDAR_MODEL=lds008` để dùng LDS-008) |
| Nút xác nhận PE4 | file `confirm` trong `~/vedc_sim/sitl_run`: mỗi lần tạo là một lần nhấn, đếm trong `$SYS` |
| LoRa RA-02 + trạm bờ ESP32 | `tools/shore_station_sim.py` và `tools/lora_radio.py`: UDP thay sóng 433 MHz, có thời gian trên không và cửa sổ nghe 1.5 s; cả hai đầu chạy **chính** `route_link.c` (F407) và `route_downlink.c` (ESP32) qua ctypes |
| Tay khiển FS-i6 | đã bỏ khỏi thuyền: bo arm khi an toàn, AUTO là chế độ duy nhất, thuyền chạy lộ trình gửi từ dashboard |

Bo ảo theo **đúng** firmware, kể cả những chỗ có thể chưa đúng ý:
- `$SYS` trường `auto` luôn là 1 (không còn công tắc SwB), không phải "Pi đang gửi AUTO": phao đứng chờ thì camera vẫn quét.
- `boat_stm32.yaml` không lấy waypoint của file: phao đứng yên tới khi `shore_station_sim.py` chuyển xuống
  một lộ trình gửi từ dashboard, và đứng lại khi nhận lộ trình rỗng hoặc đi hết lộ trình.
- `$GPS` trường `fix` là chất lượng GGA chuyển nguyên: GPS thường là **1**. Pi (`uart_comm.py`,
  `utils/nmea_packet.py gga_fix_type`) đổi 1..5 thành fix 3D, 0 và 6..8 (ước lượng, nhập tay, giả lập) thành không
  fix. Trước đây Pi coi 1 là chưa có fix và `safety.py` dừng mọi lệnh `waypoint` (`gps_stale_or_no_fix`).
- `$NAV` có `seq` không mới hơn gói trước thì bị bỏ, nhưng chỉ khi luồng NAV còn sống (≤ 300 ms): `main.py`
  khởi động lại đếm từ 1 vẫn được nhận. Gói bị bỏ được ghi "dropped" vào `stm32_events.log`.

Log trong `~/vedc_sim/sitl_run`: `pi.log` (main.py), `stm32_sim.log` (mỗi giây một dòng: chế độ, hướng
đích/hiện tại, `u`, ga hai motor, bánh lái, tốc độ, vị trí, góc camera), `stm32_events.log` (đổi chế độ,
`TXD`, gói NAV bị bỏ). `touch ~/vedc_sim/sitl_run/confirm` là nạn nhân nhấn nút xác nhận.

Lần chạy đầu (17/10/2026, model `yolov8n_320_int8.tflite` vì `yolov8n_320_drq.tflite` trong
`settings.yaml` chưa có trong repo): camera quét thấy người ở −39°, 5.7 m sau 2.5 s; phao quay mũi từ 94°
về 54° trong khoảng 6 s ở tốc độ bò rồi chạy tới. Nhưng Pi xin 0.10–0.20 m/s mà phao đi **0.6–0.75 m/s**:
ga 0.2 là 3 N mỗi motor sau (lực đẩy tối đa 15 N là số giả định của mô hình). Motor sau chỉ chạy tới, khi
Pi xin 0 thì phao trôi tiếp hơn 2 m và dừng cách tâm người 0.7 m, trong vùng giữ khoảng cách 2 m. Cần đo
tốc độ theo ga trên nước và sửa ánh xạ tốc độ → ga trong `control.c` (hoặc cho phao lùi bằng motor trước).

### Gửi lộ trình từ dashboard xuống phao

Đường thật: dashboard → Worker → trạm bờ ESP32 → LoRa → F407 → Pi ([docs/lora-route-downlink.md](../docs/lora-route-downlink.md)).
Trong giả lập, trạm bờ ảo đọc bản gửi từ Worker chạy cục bộ:

```powershell
cd esp32-lora-station\cloud
npm run dev:idp                    # IdP giả để đăng nhập admin (README của esp32-lora-station)
npx wrangler dev --port 8787       # .dev.vars có INGEST_TOKEN=dev-token
```

```bash
wsl -d Ubuntu-24.04 -- env VEDC_INGEST_TOKEN=dev-token STM32_PI_ARGS="--viewer" \
    bash /mnt/d/EMBEDDED/Competition/TKDT_2026/VEDC_2026/sim/run_boat.sh
```

Mở http://localhost:8787, đăng nhập admin, tab **Lộ trình**: đặt điểm rồi bấm **Gửi tới phao**. Bảng dưới nút
hiện "đang chờ phao nhận" → "phao đang nhận k/n" → "Pi đã nhận lộ trình và đang chạy theo nó". Không cần
Worker thì cho trạm đọc file: `VEDC_ROUTE_FILE=route.yaml` (`waypoints: [[lat, lon], ...]`, `loop`, `id`); mỗi
lần sửa file là một bản gửi mới. GPS của bo báo fix 1 như GPS thật; Pi đổi chất lượng GGA sang fix 3D (xem trên).

Log thêm: `station_sim.log` (bản gửi trạm thấy, mỗi khung `RTE` đã phát), trong `stm32_events.log` các dòng
`LoRa RTE taken: rev r, k/n points` và `RTE rev r to the Pi`, trong `pi.log` dòng `route from the dashboard (rev r)`.

Đo ngày 18/10/2026 (main.py có `modules/waypoints.py` của phiên chính, cùng móc ở mục 4 của tài liệu giao thức):
23 điểm tới Pi sau 13 s; lộ trình 3 điểm tới Pi 5 s sau khi trạm thấy bản gửi, thay lộ trình file đang chạy,
và phao đi qua điểm 1 rồi điểm 2 của nó. Dashboard đổi trạng thái theo đúng từng bước.

## Kiểm thử tự động

| Script | Kiểm |
|---|---|
| `tools/stm32_mission_test.sh` (`scripts\stm32\test_sim.bat`) | cả nhiệm vụ: đứng yên khi chưa có lộ trình, lộ trình qua LoRa, báo người kèm mức rủi ro, nút xác nhận, đèn, DỪNG PHAO, mất trạm → về, trạm trở lại |
| `tools/stm32_central_test.sh` | cảnh miền Trung: Pi thấy người, phao dừng cách người 1.2–4 m |
| `tools/stm32_web_sim.sh` (`scripts\stm32\sim_central.bat`) | cảnh miền Trung lái từ dashboard chạy cục bộ |
| `tools/heading_step_test.py` | đáp ứng bước và sine của PID giữ hướng ([media/simulation/pid](../media/simulation/pid/README.md)) |
| `tools/fleet_sim.sh`, `tools/fleet_compare.py` | đội 3 phao: chia vùng, đội hình ([media/simulation/fleet](../media/simulation/fleet/README.md)) |

```bash
bash sim/tools/stm32_central_test.sh                                   # cảnh miền Trung, khoảng 2.5 phút
MEDIA=$HOME/vedc_sim/stm32_media bash sim/tools/stm32_central_test.sh  # kèm 10 ảnh và video 30 s
```

Bài test dùng bản sao của `vedc_central.sdf` bỏ người đứng ở cửa nhà, thêm hai camera cố định để ghi hình,
và lộ trình `Rasp_Pi/config/mission_sim_central.yaml` chạy thẳng xuống kênh qua người dưới nước (x 14, y −1).
Cấu hình Pi là `sim.yaml` + `boat_stm32.yaml` + `sim_stm32.yaml`. Đạt khi Pi gửi `VICTIM_FOUND` và phao dừng
cách người 1.2–4 m. Lần đo đầu (2026-10-18): thấy người ở 11 s, dừng và giữ cách người 1.74 m.

Bo F407 ở AUTO không phanh được (hai ESC sau một chiều, motor trước không dùng), nên được lệnh dừng ở điểm
cách người 2 m thì phao còn trôi thêm khoảng 1 m: lần chạy như vậy dừng cách người 1.06 m. `sim_stm32.yaml`
vì thế đặt điểm dừng 3 m. Ghi hình: `tools/record_media.py` (`record` lưu khung hình các camera Gazebo và
viewer của Pi, `compose` chọn các mốc từ log của bo ảo rồi dựng ảnh có chú thích và video ghép đôi).

## Cảnh miền Trung, tháng 11/2025 (`--world=central`)

![Cảnh nhìn từ trên xuống: tây bên trái, bắc phía trên](docs/central_overview.jpg)

Một luồng nước dài 77 m, rộng 12 m, đi qua **hai cảnh có thật của cùng một vùng, cách nhau hai tuần**. Đây là
cảnh ghép: đợt lũ thứ hai là một đợt mưa khác, không phải do bão gây ra. Khi trình bày đừng gọi cả cảnh là
"sau bão Kalmaegi".

| | Phần một, x 0–36 m | Phần hai, x 40–77 m |
|---|---|---|
| Sự kiện | sau bão số 13 Kalmaegi, đổ bộ Đắk Lắk – Gia Lai tối 6/11/2025 | lũ ngày 19–20/11/2025 ở xã Hòa Thịnh, Đắk Lắk |
| Nơi báo chí mô tả | làng ven đầm ở Tuy Phước Đông, An Lương (Gia Lai) | thôn Phú Hữu |
| Nước | nước dâng ngập nhà hơn 1 m → dựng 1.2 m | nước tới mái nhà trong chưa đầy một giờ → dựng tới mép mái |
| Nhà | tốc mái hàng loạt → 6 nhà chỉ còn tường, đòn nóc, vài cây kèo, một tấm tôn | nhà cấp bốn ngập tới mái → 7 nhà ngói và tôn |
| Vật cản | tàu cá và thuyền thúng bị đắm, dạt bờ; cột điện đổ → 1 tàu cá nghiêng, 2 thuyền thúng, 1 cột điện gãy | thuyền cứu hộ phải lách qua bụi tre, gốc cây, cột điện gãy → 2 bụi tre, 1 cột điện gãy giữa luồng |
| Người | dân dùng thuyền thúng ra cứu hàng xóm; có gia đình ngồi trong nhà tốc mái chờ → 1 người đứng trong nước, 1 người đứng ở cửa nhà | cả làng dỡ ngói leo lên mái kêu cứu → 1 người trên mái, 3 người cùng một mái, 1 người trên mái nhà cuối luồng, 1 người dưới nước |

![Phần một, nhìn từ chỗ phao xuất phát](docs/central_part_one.jpg)
![Phần hai](docs/central_part_two.jpg)

Tọa độ từng vật ghi ở đầu `worlds/vedc_central.sdf`. Mô hình mới: `storm_house`, `wrecked_boat`,
`basket_boat`, `bamboo_clump`, `broken_pole`.

Những chỗ **không** lấy từ thực tế:

- **Mặt bằng.** Dựng theo mô tả của báo chí, không theo bản đồ hay đo đạc: không con đường thật nào được tái hiện.
  Bề rộng luồng 12 m là số của cảnh phố lũ cũ, chọn vì phao đi được, không phải bề rộng ngõ thôn thật (báo viết
  ngõ ở Lệ Thủy hẹp tới mức chỉ thuyền nhôm nhỏ luồn được).
- **Ban ngày, trời u ám.** Ngoài đời người dân kêu cứu trong đêm; model nhận diện mới chỉ được đo ban ngày.
- **Nước đứng yên**, màu xanh (lớp sóng của asv_wave_sim tự tô màu), không có dòng chảy, không có vật trôi.
- **Vị trí GPS** vẫn là Hồ Đá (điểm xuất phát mặc định), không phải Gia Lai hay Đắk Lắk.
- Mọi vật cản nhô ít nhất 0.47 m khỏi mặt nước để LiDAR (0.37 m) thấy được; ngoài đời nhiều thứ nằm thấp hơn.

```bash
python3 sim/tools/world_snapshot.py /vedc_central/overview anh.png    # chụp lại ảnh nhìn từ trên xuống
```

Nguồn: [Bão Kalmaegi giật sập nhiều nhà, nguy cơ ngập diện rộng (VnExpress)](https://vnexpress.net/bao-kalmaegi-do-bo-dak-lak-gia-lai-4960961-tong-thuat.html),
[Bão số 13 Kalmaegi gây thiệt hại nặng nề tại Đắk Lắk và Gia Lai, người dân cầu cứu (Soha)](https://soha.vn/bao-so-13-kalmaegi-quan-thao-dak-lak-gia-lai-nha-sap-ngap-khap-noi-nhieu-nguoi-cau-cuu-198251107064939468.htm),
[Bão Kalmaegi gây thiệt hại nặng nề tại nhiều nơi (Tuổi Trẻ)](https://tuoitre.vn/bao-kalmaegi-gay-thiet-hai-nang-ne-tai-nhieu-noi-20251106232940411.htm),
[36 giờ sinh tử ở rốn lũ Hòa Thịnh (Báo Xây Dựng)](https://baomoi.com/36-gio-sinh-tu-o-ron-lu-hoa-thinh-ca-lang-leo-mai-nha-keu-cuu-trong-dem-c53829410.epi),
[Tang thương ở rốn lũ Hòa Thịnh (Tiền Phong)](https://tienphong.vn/tang-thuong-o-ron-lu-hoa-thinh-canh-bao-xa-lu-co-kip-thoi-post1799204.tpo),
[Lao vào biển nước cứu người ở tâm lũ Đắk Lắk (Eva/Dân Việt)](https://eva.vn/tin-tuc/vuot-nuoc-xoay-cuu-nguoi-giua-tam-lu-dak-lak-c73a654527.html).

## Thư mục

| File | Nội dung |
|---|---|
| `env.sh` | Biến môi trường: ROS/Gazebo, GPU qua d3d12, Python của giả lập, đường dẫn mô hình và plugin sóng |
| `run_boat.sh` | Gazebo + bo F407 ảo + LiDAR ảo + trạm bờ ảo + `main.py` |
| `models/vedc_buoy/` | Catamaran 1.10 × 0.60 m, hình dáng lấy từ file CAD của đội (`meshes/*.stl`): 2 motor sau trên pod lái, 1 motor trước ở giữa đảo chiều được, pod trước quay ngược pod sau. Camera 60° trên gimbal (`/vedc_buoy/camera`), LiDAR 360° trên cột ngắn trên nóc (`/vedc_buoy/lidar`) |
| `Thuyen.ETL.STL` | file CAD gốc của đội (mm) |
| `tools/cad_to_mesh.py` | đổi file CAD sang các mesh của mô hình (thân, 3 pod, camera): mét, x hướng mũi, y sang trái, z lên |
| `worlds/vedc_lake.sdf` | Mặt nước sóng FFT, ba phao tiêu làm vật cản, một nạn nhân cách điểm xuất phát 33 m về phía đông bắc, bước vật lý 2 ms |
| `worlds/vedc_flood.sdf`, `vedc_village.sdf`, `vedc_central.sdf`, `vedc_two.sdf`, `vedc_wide*.sdf` | cảnh lũ phố, làng ngập, miền Trung, hai người, mặt nước rộng (có/không vật cản) |
| `models/victim/`, `victim_person/`, `victim_standing/` | người nổi, người ngập tới ngực, người đứng (để đặt lên mái) |
| `models/flooded_house/`, `flooded_house_tin/`, `storm_house/`, `wrecked_boat/`, `basket_boat/`, `bamboo_clump/`, `broken_pole/` | nhà ngập, nhà tốc mái, tàu đắm, thuyền thúng, bụi tre, cột điện gãy |
| `models/vedc_waves/`, `vedc_flood_waves/` | sóng của asv_wave_sim trên lưới 128 ô; gió 2.5 m/s (hồ) và 1.5 m/s (lũ) |
| `tools/stm32_board_sim.py` | STM32F407 ảo cho `main.py`: giao thức, PID giữ hướng, trộn bánh lái và motor của firmware F4, beacon LoRa |
| `tools/shore_station_sim.py` | trạm bờ ESP32 ảo: nghe beacon, đẩy lên Worker, trả lời bằng ACK hoặc khung lộ trình `RTE` |
| `tools/lora_radio.py`, `tools/route_radio_shim.c` | đường LoRa ảo (UDP, thời gian trên không) và lớp ctypes để hai trạm ảo chạy mã C của firmware |
| `tools/ld14_emulator.py`, `tools/lds008_emulator.py` | LiDAR ảo: luồng nối tiếp của LD14 / LDS-008 từ LiDAR Gazebo |
| `tools/record_media.py`, `tools/capture_view.py`, `tools/world_snapshot.py`, `tools/gimbal_poses.sh` | ghi ảnh, video, ảnh gimbal |

### Mô hình CAD của phao

Hình dáng phao trong Gazebo là file CAD của đội. Khi có bản CAD mới, xuất lại STL rồi chạy:

```bash
python3 sim/tools/cad_to_mesh.py sim/Thuyen.ETL.STL sim/models/vedc_buoy/meshes
```

File CAD để nguyên như phần mềm xuất ra: đơn vị mm, chiều dài theo trục Z (mũi ở Z nhỏ), bề ngang theo X,
chiều cao theo Y. Script xoay về hệ trục Gazebo, đổi sang mét, đặt đáy hai thân thấp hơn gốc tọa độ 5 cm,
rồi cắt khối CAD liền thành các phần chuyển động được:

| Mesh | Gắn vào | |
|---|---|---|
| `hull.stl` | thân | màu cam |
| `pod_rear_left.stl`, `pod_rear_right.stl` | hai pod sau | xoay theo servo lái |
| `pod_front.stl` | pod trước | xoay ngược pod sau |
| `camera.stl` | camera | xoay theo servo camera |

Những chỗ giả lập **khác file CAD**:

- **Motor trước hạ thấp 9 cm.** Trong CAD, tâm chân vịt trước (rộng 12 cm) chỉ thấp hơn mặt nước khoảng
  2 cm ở tải 15 kg, nửa trên nằm trên mặt nước. Giả lập đặt tâm thấp hơn gốc tọa độ 11 cm, ngang hai
  chân vịt sau, và vẽ thêm một thanh nối lên trần hầm giữa hai thân.
- **Thêm LiDAR.** CAD chưa có. Giả lập đặt nó trên cột ngắn trên nóc, phía mũi, mặt quét cao 0.37 m: vừa
  đủ vượt camera (0.305 m) và đầu anten (0.355 m). Thấp hơn thì nó quét trúng hai thứ này và coi là vật cản
  dính sát phao.

Các mesh chỉ quyết định **hình dáng nhìn thấy**. Còn lại vẫn khai trong `model.sdf`:

- **lực nổi và lực cản**: hai khối hộp 1.10 × 0.14 × 0.20 m đặt đúng chỗ hai thân. Lực nổi tính trên
  từng tam giác mỗi bước 2 ms, nên mesh hơn 9 000 tam giác của thân sẽ làm giả lập chậm hẳn;
- **khối lượng 15 kg** và quán tính;
- **vị trí motor và camera**, đo trên CAD: chân vịt sau ở (-0.40, ±0.234, -0.115) m, chân vịt trước ở
  (0.19, 0, -0.11) m sau khi hạ, camera ở (0.41, 0, 0.295) m. Vị trí các link trong `model.sdf` phải khớp
  với các hằng số ở đầu `cad_to_mesh.py`.

Chân vịt không quay trên hình (lực đẩy vẫn đúng). STL không mang màu: màu đặt trong `model.sdf`.

### Thông số module trong giả lập

| Module thật | Trong giả lập | Nguồn |
|---|---|---|
| Thân 110 × 60 cm, **15 kg** | khối lượng và quán tính của `base_link` | đội cung cấp |
| Pin 12 V, 5600 mAh | điện áp pin của bo F407 ảo (`stm32_board_sim.py`, file `battery` trong thư mục chạy) | đội cung cấp |
| Servo pod **DS51150-12V** | tốc độ khớp pod 5 rad/s (0.21 s/60° ở 12 V) | thông số nhà sản xuất |
| Servo camera **SG90** | khớp `camera_pan_joint`, ±90°, 10 rad/s; lệnh góc (rad, dương là quay phải) trên `/model/vedc_buoy/joint/camera_pan_joint/cmd_pos` | thông số phổ biến của SG90 |
| Camera **OV9726**, ống kính **60°** | 640 × 480, góc nhìn ngang 60° (dọc 46.8° ở tỉ lệ 4:3); `settings.yaml` của Pi cũng đặt 60°. Phát 15 khung/giây: số tự chọn cho giả lập, chưa đối chiếu với camera thật | mã camera và góc: đội cung cấp |
| LiDAR **LDROBOT LD14** | 384 điểm/vòng (2300 mẫu/giây ở 6 vòng/giây), tầm 0.15–8 m, UART 115200 | [bảng thông số Waveshare](https://waveshare.com/wiki/Triangulation_LiDAR_LD14) |
| GPS | vị trí phao trong Gazebo, đổi sang GPS quanh `HOME_LOCATION` | — |

### Những số còn giả định

- **LiDAR LD14**: độ cao gắn và nhiễu trong mô hình là tự chọn. Bản LD14P khác: 4000 mẫu/giây và
  230400 baud. Khả năng làm việc ngoài nắng chưa thử.
- **DS51150** có bản 180° và 270°; mô hình đang để pod ±45° trên 1000–2000 µs.
- Thân 0.14 × 0.20 m; lực đẩy ±15 N mỗi motor sau và ±10 N motor trước (motor, chân vịt chưa có thông số).
- Tốc độ chạy model trên Pi 4 (giả lập chưa giới hạn theo tốc độ Pi).

Quán tính chân vịt để 0.1 kg·m² (lớn hơn thật nhiều): link quay nhẹ làm bộ giải vật lý rung mạnh.

## Lưu ý

- **Tốc độ giả lập:** góc dưới phải cửa sổ Gazebo là real-time factor (RTF). Đo trên laptop dev (headless): 0.45 với bước
  1 ms + lưới sóng 256 + barrage; khoảng 1.0 với cấu hình hiện tại. Chi phí chính là lực nổi tính trên
  từng tam giác thân tàu mỗi bước — mỗi vật nổi thêm vào thế giới đều làm chậm. Camera/LiDAR gần như
  không ảnh hưởng.
- **GPU:** WSLg mặc định render bằng CPU (llvmpipe), sóng sẽ rất giật. `env.sh` đặt
  `GALLIUM_DRIVER=d3d12` để dùng card NVIDIA. Kiểm tra: `glxinfo -B` phải ra `D3D12 (NVIDIA ...)`.
- **Sóng:** gió 2.5 m/s (sóng khoảng 0.13 m), hợp với hồ kín như Hồ Đá. Gió 5 m/s của bản gốc là sóng
  biển khoảng 0.5 m, quá lớn cho phao 1.1 m.
- **Test song song:** các script test đặt `GZ_PARTITION` riêng nên chạy được cạnh `run_boat.sh`.
- Khi tắt Gazebo có thể thấy `OGRE EXCEPTION ... mHlmsGlobalIndex` — lỗi lúc hủy cảnh của Gazebo,
  vô hại.
