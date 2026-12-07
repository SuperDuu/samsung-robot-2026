# Samsung Robot 2026 (ITC 2026)

Hệ thống phần cứng và firmware cho đội robot **Samsung Robot 2026** (thể lệ ITC 2026), gồm robot điều khiển tay 4 bánh X-Omni, robot tự động dò line, các bo điều khiển động cơ PID qua RS-485 và tay cầm PS2 không dây HC-12.

## Cấu trúc thư mục

| Thành phần | Mô tả ngắn |
| :--- | :--- |
| [`firmware/MainSamsungRB`](firmware/MainSamsungRB) | Firmware robot điều khiển tay (`STM32F405RGT6`): động học 4 bánh X-Omni Field-Centric (`BNO055` / `BNO085`), điều khiển servo kẹp/nâng, cầu nối RF HC-12 và RS-485 Master. |
| [`firmware/MainRB2`](firmware/MainRB2) | Firmware robot tự động (`STM32F405RGT6`): dò line kép `2x8` qua `CD4067`, tránh vật cản với 4 cảm biến ToF `VL53L1X`, điều khiển 2 bánh vi sai và cách ly gói trực tiếp từ `tdk`. |
| [`firmware/PidBoard`](firmware/PidBoard) | Firmware bo lái động cơ Cầu H `HB_RBC` (`STM32G030F6Px`): vòng PID vị trí/tốc độ `1 kHz`, lưu cấu hình Flash Page 15, giao tiếp RS-485 Slave. |
| [`firmware/tdk`](firmware/tdk) | Firmware tay cầm điều khiển (`STM32G030F6Px`): đọc tay PS2, mã hóa lệnh `uint8_t` kèm tag xác thực `0xA5`, phát RF `50 Hz` qua HC-12. |
| [`hardware/PCB`](hardware/PCB) | Sơ đồ nguyên lý, layout KiCad và Gerber cho các mạch `MainRB`, `HB_RBC`, `LINE_BOARD`, `tay_dk`. |
| [`hardware/CAD`](hardware/CAD) | Các chi tiết cơ khí CAD (`.SLDPRT`) cho bánh omni `58 mm` và gá động cơ `GB37`. |
| [`tests`](tests) | Bộ kiểm thử đơn vị và phản nghiệm trên host Linux (kèm [Makefile](Makefile) biên dịch với ASan + UBSan). |
| [`docs`](docs) | Tài liệu thể lệ cuộc thi ITC 2026. |

## Kiểm thử & Biên dịch

- **Chạy toàn bộ kiểm thử trên máy tính (`ASan + UBSan`):**
  ```bash
  make clean && make test
  ```
- **Biên dịch firmware STM32 (cần `arm-none-eabi-gcc` của STM32CubeIDE):**
  ```bash
  make -C firmware/MainSamsungRB/Debug clean all
  make -C firmware/tdk/Debug clean all
  ```

## Điều khiển tay cầm (`tdk` -> `MainSamsungRB`)

- **Joystick trái:** Di chuyển Field-Centric (chế độ thường: tiến/lùi `+20%`, ngang `-20%`, chéo `70%`; giữ `L1` để chạy nhanh `100%`).
- **`L2` / `R2`:** Xoay tinh chỉnh góc (`±25°` được giữ lại làm gốc bù cho các nút quay góc); giữ `L1 + L2/R2` để xoay nhanh.
- **Tam giác / Vuông / X / Tròn / `R3`:** Quay nhanh về góc `0° / +90° / 180° / -90°` hoặc xoay `±45°`.
- **D-pad / Cần phải:** D-pad đi chậm `30%`; cần phải điều khiển servo `360°` (hoạt động đồng thời ngay cả khi giữ `L1`).
- **Kẹp hộp (`R1`):** Khi bật nguồn ở trạng thái mở (`0°`), bấm lần 1 để kẹp (`35°` + tự nâng nhẹ); khi đang kẹp, nhấp nhanh để mở kẹp bình thường, giữ `> 1 s` để mở kẹp rồi tự phát lệnh `START` sang robot tự động (`RF_NODE_AUTO` / `MainRB2`, lặp lại mỗi `0.5 s` nếu tiếp tục giữ).
- **`START` / `SELECT`:** `START` gửi lệnh khởi chạy sang `MainRB2`; `SELECT` xóa lỗi `PidBoard` (giữ `>= 1 s` lưu hiệu chuẩn IMU tại chỗ); `SELECT + START` bật/tắt Field-Centric.
