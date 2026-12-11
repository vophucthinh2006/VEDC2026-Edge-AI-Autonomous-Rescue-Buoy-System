# Mô phỏng Proteus — STM32F401VE + FreeRTOS

Bản mô phỏng của firmware F407 (`../`) cho BTL: Proteus 8.17 không có model STM32F407,
nên dùng STM32F401VE (cùng lõi Cortex-M4, cùng LQFP100). Cùng các task, mutex, hàng đợi
và **các module dùng lại nguyên vẹn** từ bản F407; cảm biến thay bằng biến trở.

| File | Nội dung |
|---|---|
| `Proteus_F401.ioc` | CubeMX: HSI 16 MHz không PLL, FreeRTOS CMSIS-V2 (heap_4 16 KB), timebase TIM11, SPI1, ADC1, USART2 |
| `Core/Src/main.c` | 4 task trong USER CODE 4 (sensor, telemetry, button, ui) |
| `Core/Src/freertos.c` | `dataMutex` (kế thừa ưu tiên), `uiQueue` 8 × `uint8_t`, hook tràn stack |
| `Port/ARM_CM3/` | Port FreeRTOS ARM_CM3 (chép từ STM32Cube FW_F4 V1.28.3), xem mục 4 |
| `BTL_Proteus.pdsprj` | Sơ đồ Proteus, Program File = `build\Debug\Proteus_F401.elf` (đường dẫn tương đối) |

## 1. Chạy

```powershell
cmd /c build.bat          # ra build\Debug\Proteus_F401.elf
```

Mở `BTL_Proteus.pdsprj` trong Proteus 8 Professional, nhấn Run. Biến trở RV1/RV2 xoay bằng
hai nút đỏ ▲/▼ bên cạnh; nút PA0 đổi trang TFT, nút PE4 đếm số lần nhấn (`$SYS` và trang 2).

### Demo khi báo cáo (khoảng 2 phút)

File `.elf` đã có sẵn trong `build\Debug\`, không cần build. Đã chạy thử từ bản giải nén của zip nộp bài
trên Proteus 8.17 SP2; phiên bản Proteus cũ hơn có thể không mở được sơ đồ. Giải nén vào thư mục có tên
**không dấu** (Proteus báo "Could not open file" nếu đường dẫn có chữ tiếng Việt có dấu).

1. Mở `BTL_Proteus.pdsprj`, nhấn ▶ (góc trái dưới). Mô phỏng chạy chậm hơn thời gian thực khoảng
   3–4 lần, nên đợi vài giây sau mỗi thao tác.
2. TFT hiện trang **IMU**; cửa sổ Virtual Terminal ra `$IMU`, `$SYS` mỗi 500 ms (thời gian mô phỏng).
   Không thấy cửa sổ này thì mở Debug ▸ Virtual Terminal.
3. Nhấn nút đỏ ▲/▼ của **RV1** vài lần: Heading trên TFT và trong `$IMU` đổi theo.
4. Nhấn nút **PA0** (cạnh R2, trên bên trái): TFT sang trang **BATTERY + SYSTEM**.
5. Nhấn nút **PE4** (cạnh R1, dưới bên phải) vài lần: `PE4 presses` tăng.
6. Nhấn ▲/▼ của **RV2**: `Batt` đổi trong khoảng 9,0–12,6 V. Nhấn PA0 lần nữa để quay lại trang IMU.

Sau khoảng 3,5 phút mô phỏng, Virtual Terminal đầy bộ đệm và ngừng hiện dòng mới (firmware vẫn chạy,
TFT vẫn cập nhật). Chuột phải vào cửa sổ terminal ▸ **Clear Screen** là dòng mới hiện lại ngay.

Dự phòng nếu máy demo không chạy được Proteus: ảnh kết quả ở `../docs/btl/proteus/` và chương 8 báo cáo.

## 2. Nối dây

| Tín hiệu | Chân F401 | Linh kiện Proteus |
|---|---|---|
| TFT SCK | PB3 (SPI1_SCK) | LCD1 `D/C/SCL`, nhãn `LCD_SCLK` |
| TFT SDA | PB5 (SPI1_MOSI) | LCD1 `D0`, nhãn `LCD_IN` |
| TFT CS | PD0 | LCD1 `CS`, nhãn `LCD_CS` |
| TFT D/C | PD1 | LCD1 `WR/D/C`, nhãn `D/C` |
| TFT RES | PD2 | LCD1 `RES`, nhãn `RST` |
| Nút USER (đổi trang) | PA0, pull-down | BUTTON lên +3.3V, R2 10 k xuống GND |
| Nút xác nhận | PE4, pull-up | BUTTON xuống GND, R1 10 k lên +3.3V |
| Heading 0..360° | PA1 (ADC1_IN1) | RV1 (POT-HG) giữa +3.3V và GND |
| Điện áp pin 9.0..12.6 V | PA4 (ADC1_IN4) | RV2 (POT-HG) giữa +3.3V và GND |
| UART TX | PA2 (USART2_TX) | VIRTUAL TERMINAL `RXD`, 115200 8N1 |
| UART RX | PA3 (USART2_RX) | VIRTUAL TERMINAL `TXD` |
| ADC tham chiếu | VDDA, VREF+ / VSSA | +3.3V / GND |

Các chân cấu hình ST7735R (IM2..IM0, SPI4W = SPI 4 dây; D1..D17, RD lên VCC; GM, LCM…) lấy
nguyên khối từ mẫu Labcenter `SAMPLES\VSM for AVR\Arduino ST7735R TFT LCD`.

## 3. Khác bản F407

| F407VG (phần cứng thật) | F401VE (Proteus) | Lý do |
|---|---|---|
| UART4 tới Pi/PC | USART2 → Virtual Terminal | F401 không có UART4 |
| Timebase TIM7 | TIM11 | F401 không có TIM6/7 |
| BNO055 (I2C3), INA226 (I2C1) | Biến trở RV1/RV2 qua ADC1 | Proteus không có model |
| LoRa SX1278, GPS, ESC, servo | Không có | Proteus không có model; ngoài phạm vi trình bày |
| 5 task | 4 task (`sensorTask` thay `controlTask`, không có `loraTask`) | |
| 168 MHz (PLL) | 16 MHz HSI | Mô phỏng nhẹ hơn |

Dùng lại nguyên vẹn, không sửa, không `#ifdef`: `../Modules/ST7735/st7735.c`, `../App/ui_pages.c`,
`../App/confirm_button.c`, `../Modules/PiLink/uart_protocol.c`, `../App/txd_queue.c`.

## 4. Chỉnh riêng cho mô phỏng

Model CM4 / ST7735R của Proteus khác chip thật ở vài chỗ; các chỉnh sửa chỉ nằm trong thư mục này:

- **DWARF 2** (`add_compile_options(-gdwarf-2 -gstrict-dwarf)`): trình nạp ELF của Proteus không đọc
  DWARF 5 mặc định của GCC 14 ("Abbreviation code '0' not found").
- **Soft float + port ARM_CM3** (`cmake/gcc-arm-none-eabi.cmake`, `CMakeLists.txt`): với port
  ARM_CM4F, lần chuyển ngữ cảnh đầu tiên khôi phục sai khung (PC = 0x61000000, R4..R11 = 0xA5A5A5A5).
- **`configASSERT` tắt** (`FreeRTOSConfig.h`): model cài nhiều bit ưu tiên NVIC hơn 4, kiểm tra
  `configPRIO_BITS` trong `xPortStartScheduler` làm treo.
- **SPI1 CPHA = 2EDGE** (`.ioc`): ST7735R của Proteus nhận lệnh lệch 1 bit ở mode 0
  (0x01 → 0x03, 0x11 → 0x23); chip thật dùng mode 0 như bản F407.
- **`\r` sau mỗi câu**: Virtual Terminal cần CR để xuống dòng; Pi chỉ cần `\n`.
- **`float_format_lock`**: uiTask và telemetryTask định dạng số thực khi scheduler tạm dừng,
  `__malloc_lock` khoá malloc — không có thì treo trong `printf` sau 4..8 s.

## 5. Ảnh kết quả

`../docs/btl/proteus/`: `a_so_do_nguyen_ly.png` (File ▸ Export Graphics ▸ Bitmap 200 DPI),
`b_tft_imu.png`, `c_tft_system.png` (sau 3 lần nhấn PE4 và 1 lần nhấn PA0),
`d_virtual_terminal.png`, `e_heading_rv1.png` (RV1 34 % → 122.4°, 85 % → 306.0°).

## 6. Giới hạn

- Mô phỏng chạy chậm hơn thời gian thực (CPU load 70–80 %); thời gian trong ảnh là thời gian mô phỏng.
- Vạch trắng ở mép phải/dưới TFT: model là ST7735R 132×162, firmware vẽ 128×160.
- Không mô phỏng điều khiển động cơ, LoRa, GPS, IMU thật; roll/pitch cố định 0, calib 3/3.
