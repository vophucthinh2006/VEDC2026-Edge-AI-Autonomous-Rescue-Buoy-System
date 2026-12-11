# Ghi chú thuyết trình – slide Canva "BTL LTHTN" (khoảng 6 phút 35 giây, 2 người)

| Người nói | Slide | Thời gian |
|---|---|---|
| Trần Đức Huy | 1–8: mở đầu, tổng quan, phần cứng, các task, lưu đồ | 0:00 – 3:20 |
| Võ Quang Vinh | 9–19: lệnh UART, màn hình, FreeRTOS, mô phỏng, kết thúc | 3:20 – 6:35 |

## 1. Bìa — Huy (0:00–0:10)
Em chào cô và các bạn. Nhóm 4 xin trình bày đề tài firmware cho bộ điều khiển phao cứu hộ tự hành trên STM32F407 dùng FreeRTOS.

## 2. Mục lục — Huy (0:10–0:25)
Bài trình bày gồm năm phần: tổng quan đề tài, phần cứng, firmware, ứng dụng FreeRTOS và mô phỏng. Em là Huy, trình bày tổng quan, phần cứng và các lưu đồ firmware; bạn Vinh trình bày phần lệnh UART, màn hình, FreeRTOS và mô phỏng.

## 3. Tổng quan đề tài — Huy (0:25–1:00)
Phao có hai bộ xử lý nói chuyện với nhau qua UART. Raspberry Pi 5 xem hình từ camera, tìm người gặp nạn và chọn đường đi. Phần nhóm làm trong bài tập lớn là khối bên phải: STM32F407 chạy FreeRTOS, đọc cảm biến hướng, pin và GPS, điều khiển động cơ, servo, đèn, còi và liên lạc với trạm bờ qua LoRa. Ngoài ra phao có màn hình TFT và hai nút bấm để xem trạng thái ngay trên phao, và gửi số liệu lên máy tính qua UART. Kết quả tóm tắt bên phải: 5 task FreeRTOS, 4 tầng phần mềm, 16 trên 16 bài test đạt.

## 4. Phần cứng hệ thống — Huy (1:00–1:30)
Đây là sơ đồ phần cứng. Ô nhỏ trên mép mỗi khối là giao thức nối hai khối. Bên trái là cảm biến đi vào STM32: GPS qua UART, cảm biến hướng BNO055 và cảm biến pin INA226 qua I2C, nút nhấn qua GPIO. Bên phải là thiết bị STM32 điều khiển: màn hình TFT và module LoRa qua SPI, servo và ba ESC động cơ qua PWM. Nguồn tách riêng 5 V cho mạch và 12 V cho động cơ.

## 5. Sơ đồ chân — Huy (1:30–1:50)
Bảng này là các chân nối trên STM32F407. Điểm cần lưu ý là màn hình dùng SPI1 ở chân thay thế PB3, PB5, vì chân mặc định đã dùng cho động cơ. Hai nút tách riêng: PA0 để đổi trang, PE4 để người được cứu báo đã nhận phao.

## 6. Các task của hệ thống — Huy (1:50–2:20)
Bên trong STM32, mỗi nhóm việc là một task. controlTask chạy mỗi 10 ms, đọc cảm biến và điều khiển động cơ. telemetryTask mỗi 100 ms gửi số liệu cho Pi. loraTask mỗi 1 ms lo liên lạc với trạm bờ. buttonTask và uiTask đọc nút và vẽ màn hình. Thiết bị vào ở bên trái, thiết bị ra ở bên phải.

## 7. Lưu đồ controlTask và máy trạng thái LoRa — Huy (2:20–2:50)
Bên trái là controlTask: khoá dữ liệu chung, đọc IMU và pin. Nếu IMU lỗi thì dừng động cơ trước rồi mới khởi động lại IMU, vì việc này mất tới 2 giây. Sau đó điều khiển động cơ, trả lời Pi khi có báo phát hiện người, mở khoá và ngủ tới chu kỳ sau. Bên phải là máy trạng thái LoRa ba trạng thái: IDLE chờ đến lượt, TX phát tin, RX nghe trạm bờ trả lời. Phao gửi tin định kỳ 5 giây, tin chẩn đoán 10 giây, và gửi ngay khi có sự kiện.

## 8. Lưu đồ nút nhấn, hiển thị và nhận khung UART — Huy (2:50–3:20)
buttonTask đọc nút PA0 mỗi 10 ms, nút phải ổn định 50 ms mới tính một lần bấm, rồi gửi sự kiện "sang trang" vào hàng đợi. uiTask chờ sự kiện tối đa 250 ms: có sự kiện thì sang trang, không thì vẽ lại số liệu. Lưu đồ bên phải là phần nhận UART trong ngắt: gom từng byte thành dòng, kiểm tra đúng dạng và đúng checksum rồi mới xử lý lệnh, sai thì bỏ dòng. Phần tiếp theo bạn Vinh sẽ trình bày.

## 9. Lệnh UART: Raspberry Pi → STM32 — Vinh (3:20–3:45)
Em là Vinh. Mỗi lệnh UART là một dòng chữ bắt đầu bằng dấu đô la, cuối dòng có mã checksum. Pi gửi xuống các lệnh chính: NAV chọn chế độ, tốc độ, hướng; HBT báo Pi còn sống, mất tín hiệu thì động cơ dừng; TXD báo phát hiện người; ngoài ra có MAN lái tay, CAM chỉnh camera và SOS báo khẩn.

## 10. Lệnh UART: STM32 → Raspberry Pi — Vinh (3:45–4:05)
Chiều ngược lại, STM32 gửi IMU, GPS và SYS mỗi 100 ms; ACK xác nhận tin báo có người; LNK báo liên lạc với bờ mỗi giây, mất bờ quá 60 giây thì Pi đưa phao về.

## 11. Giao diện màn hình TFT hai trang — Vinh (4:05–4:20)
Màn hình có hai trang: trang IMU với hướng và góc nghiêng, trang hệ thống với pin, chế độ chạy và số lần bấm PE4.

## 12. Các task FreeRTOS — Vinh (4:20–4:50)
Năm task được xếp ưu tiên theo mức nguy hiểm khi bị trễ. controlTask cao nhất vì động cơ phải dừng kịp khi Pi mất lệnh quá 300 ms; loraTask chạy mỗi 1 ms; màn hình và nút ở mức thấp nhất vì không ảnh hưởng an toàn.

## 13. Giản đồ thời gian — Vinh (4:50–5:20)
Quanh mốc 100 ms, các task cùng đến hạn chạy lần lượt theo ưu tiên vì chỉ có một CPU. Đoạn gạch chéo là kế thừa ưu tiên: telemetryTask đang giữ khoá nên được nâng lên chạy nốt, rồi loraTask mới chạy.

## 14. Đồng bộ và trao đổi dữ liệu — Vinh (5:20–5:40)
Dữ liệu chung được bảo vệ bằng mutex dataMutex: task nào dùng thì khoá, dùng xong mới mở. Nút nhấn đi riêng qua hàng đợi uiQueue tới uiTask.

## 15. Mạch mô phỏng Proteus — Vinh (5:40–5:55)
Proteus không có STM32F407 nên nhóm dùng STM32F401VE cùng lõi Cortex-M4; hai biến trở thay cho cảm biến hướng và cảm biến pin.

## 16. Kết quả mô phỏng — Vinh (5:55–6:15)
Khi chạy, xoay RV1 thì hướng trên màn hình đổi từ 122,4 lên 306 độ; bấm PA0 thì sang trang pin; Virtual Terminal nhận đều các dòng IMU, SYS với checksum đúng.

## 17. Bản đồ mô phỏng Gazebo — Vinh (6:15–6:25)
Nhóm cũng mô phỏng toàn bộ phao trên Gazebo, tìm người và tránh vật cản.

## 18. Thử nghiệm thực tế — Vinh (6:25–6:30)
Và đây là phao chạy thử tại hồ bơi Nhà khách ĐHQG-HCM.

## 19. Cảm ơn — Vinh (6:30–6:35)
Nhóm em xin cảm ơn cô và các bạn đã lắng nghe.
