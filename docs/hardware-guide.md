# Tài liệu phần cứng UAV

## 1. Sơ đồ chân ESC 4-in-1

### 1.1. Đầu nối 8 pin

Nhìn trực diện vào đầu nối 8 pin, thứ tự chân từ trái sang phải:

| Vị trí | Tín hiệu | Mô tả |
|---:|---|---|
| 1 | GND | Mass |
| 2 | VCC | Nguồn |
| 3 | 1 | Tín hiệu điều khiển motor 1 |
| 4 | 2 | Tín hiệu điều khiển motor 2 |
| 5 | 3 | Tín hiệu điều khiển motor 3 |
| 6 | 4 | Tín hiệu điều khiển motor 4 |
| 7 | NC | Không kết nối |
| 8 | CURR | Tín hiệu đo dòng điện tiêu thụ của ESC |

### 1.2. Vị trí motor

| Motor | Vị trí |
|---|---|
| Motor 1 | Phía trên bên phải |
| Motor 2 | Phía trên bên trái |
| Motor 3 | Phía dưới bên phải |
| Motor 4 | Phía dưới bên trái |

Vị trí theo hình in trên ESC MAMBA F40 MK2, nhìn từ trên xuống với đầu nối tín hiệu 8 pin ở bên trái. Tham khảo hình [sơ đồ chân ESC](assets/esc-pinout.png) và sơ đồ nhà sản xuất.

## 2. Linh kiện của UAV

| Linh kiện | Số lượng | Ghi chú |
|---|---:|---|
| STM32 | 1 | STM32F103C8T6 |
| Raspberry Pi | 1 | Raspberry Pi 4 |
| ICM-20602 | 1 | Cảm biến gia tốc và con quay hồi chuyển |
| BMP388 | 1 | Cảm biến áp suất, dùng để ước lượng độ cao |
| Động cơ | 4 | X-nova Smooth Line 2207, 1850 KV |
| ESC 4-in-1 | 1 | MAMBA F40 MK2, BLHeli_S CH40, DShot300/600, 3–6S LiPo, không có BEC |
| Pin LiPo 3S | 1 |  |
| Cánh quạt | 4 |  |
| Mạch nguồn 5 V | 1 |  |

## 3. Kết nối cảm biến với STM32F103C8T6

Các bảng dưới đây mô tả chức năng chân trên module cảm biến. Chúng không chỉ định chân GPIO cụ thể trên STM32; cần đối chiếu sơ đồ đấu dây của dự án trước khi kết nối.

### 3.1. ICM-20602
https://product.tdk.com/system/files/dam/doc/product/sensor/mortion-inertial/imu/data_sheet/ds-000176-icm-20602-v1.1.pdf#:~:text=3%20mm%20x%203%20mm%20x%200.75%20mm,I2C%20and%20high%20speed%20SPI%20at%2010%20MHz.

Các nhãn chân có thể khác đôi chút tùy module. Bảng dưới đây dùng các nhãn thường gặp trên breakout ICM-20602.

| Chân | Chức năng |
|---|---|
| VCC | Chân cấp nguồn cho module; dùng đúng mức điện áp được module hỗ trợ. |
| GND | Mass chung với STM32. |
| SCL/SPC | Xung clock I²C (SCL) hoặc xung clock SPI (SPC/SCK). |
| SDA/SDI | Dữ liệu I²C hai chiều (SDA) hoặc dữ liệu vào SPI (SDI). |
| SA0/SDO | Trong chế độ I²C, chọn bit địa chỉ thấp nhất: SA0 = 0 cho địa chỉ 7-bit `0x68`, SA0 = 1 cho `0x69`. Trong chế độ SPI, SDO là dữ liệu đầu ra từ cảm biến. |
| CS | Chọn giao tiếp SPI khi ở mức LOW. Khi dùng I²C, giữ CS ở mức HIGH theo yêu cầu của cảm biến/module. |
| INT | Ngõ ra ngắt; có thể báo sự kiện như dữ liệu đo mới để STM32 đọc đúng thời điểm. |
| FSYNC | Ngõ vào đồng bộ khung/tín hiệu ngoài; thường không cần dùng trong ứng dụng đọc gia tốc và vận tốc góc cơ bản. |

### 3.2. BMP388
https://cdn-learn.adafruit.com/downloads/pdf/adafruit-bmp388.pdf

Danh sách dưới đây theo các nhãn `VIN`, `3Vo`, `GND`, `SCK`, `SDO`, `SDI`, `CS` và `INT` trên module. Thứ tự vị trí vật lý có thể khác giữa các phiên bản breakout.

| Chân | Chức năng |
|---|---|
| VIN | Ngõ vào cấp nguồn cho module; sử dụng trong dải điện áp được nhà sản xuất module quy định. |
| 3Vo | Ngõ ra nguồn 3,3 V từ bộ ổn áp trên module. Đây là ngõ ra, không dùng thay cho VIN. |
| GND | Mass chung với STM32. |
| SCK | Xung clock SPI (SCK) hoặc xung clock I²C (SCL). |
| SDO | Dữ liệu đầu ra SPI. Khi dùng I²C, chân này chọn địa chỉ: nối LOW để dùng địa chỉ 7-bit `0x76`, hoặc HIGH để dùng `0x77`. |
| SDI | Dữ liệu vào SPI (SDI) hoặc dữ liệu I²C hai chiều (SDA). |
| CS | Chân chọn SPI, tác động ở mức LOW. Khi dùng I²C, giữ CS ở mức HIGH theo yêu cầu của cảm biến/module. |
| INT | Ngõ ra ngắt có thể cấu hình, ví dụ để báo dữ liệu mới hoặc sự kiện do cảm biến hỗ trợ. |

BMP388 hỗ trợ SPI và I²C. Khi đấu nối, chọn một giao tiếp và nối các chân tương ứng; không nhầm tên chân theo SPI với chức năng tương đương của chúng trong I²C.

## 4. Sơ đồ mạch tham khảo

Xem [sơ đồ mạch](circuit-diagram.md) để tham khảo phương án nối cảm biến, ESC, nguồn và Raspberry Pi với STM32F103C8T6. Vị trí motor cần đọc theo hướng bo mạch trong hình ESC; pinout và cách đấu nối thực tế vẫn phải xác minh theo đúng phiên bản linh kiện.

## 5. Firmware Keil và chạy thử cảm biến ICM-20602 + BMP388

### 5.1. Chọn chế độ firmware

Mở [project Keil](../firmware/keil/UAV.uvprojx), sửa một dòng `APP_MODE` trong [app_Cfg.h](../firmware/src/app/app_Cfg.h), rồi Build (F7) và nạp bằng ST-Link:

| `APP_MODE` | Chức năng |
|---|---|
| `APP_MODE_SENSOR_TEST` (mặc định) | Test toàn bộ chức năng ICM-20602 và BMP388, xuất ra Hercules. Motor luôn giữ 1000 µs. |
| `APP_MODE_MOTOR_BENCH` | Chương trình thử motor/ESC (mục 6). |
| `APP_MODE_FLIGHT` | Bộ điều khiển cân bằng: lọc Mahony + PID tầng (mục 7). |

### 5.2. Đấu dây (theo [sơ đồ mạch](assets/circuit-diagram.svg))

| STM32F103C8T6 | ICM-20602 | BMP388 |
|---|---|---|
| PA5 (SPI1_SCK) | SCL/SPC | SCK |
| PA6 (SPI1_MISO) | SA0/SDO | SDO |
| PA7 (SPI1_MOSI) | SDA/SDI | SDI |
| PB12 | CS | – |
| PB0 | – | CS |
| PB1 | INT | – |
| PB10 | – | INT |
| 3V3 | VCC | VIN |
| GND | GND | GND |

UART: PA9 (TX) → RX của USB–UART 3,3 V, PA10 (RX) → TX, GND chung. Hercules: 115200 baud, 8-N-1. Để gõ lệnh, nhập một ký tự rồi bấm Send.

### 5.3. Bài test tự động khi khởi động

Đặt board nằm yên trên mặt phẳng rồi reset. Trước các bài test, firmware chạy **SPI SCAN**: thử ICM ở SPI mode 3/0 (hai tốc độ) và thử BMP trên SPI1 (PA5/6/7) và SPI2 (PB13/14/15), rồi tự chọn tổ hợp trả lời đúng. Kết quả scan in ra dòng cần sửa trong `spi_bus_Cfg.h` để chế độ FLIGHT dùng cùng cấu hình. Bài test mất khoảng 15 giây; mỗi mục in chi tiết và kết quả `PASS`/`FAIL`, cuối cùng in tổng kết.

| Mục | ICM-20602 | Mục | BMP388 |
|---|---|---|---|
| ICM-01 | Khởi tạo, `WHO_AM_I` = 0x12, đọc lặp ổn định | BMP-01 | Khởi tạo, `CHIP_ID` = 0x50 (BMP390 = 0x60) |
| ICM-02 | Ghi/đọc lại thanh ghi (kiểm tra MOSI) | BMP-02 | Soft reset, thanh ghi `ERR`/`EVENT` |
| ICM-03 | Đọc accel/gyro, \|a\| ≈ 1 g, dữ liệu không bị treo | BMP-03 | In 14 hệ số hiệu chuẩn NVM |
| ICM-04 | Cảm biến nhiệt độ | BMP-04 | Ghi/đọc lại thanh ghi |
| ICM-05 | Cờ `DATA_RDY`, đo tốc độ lấy mẫu (500 Hz) | BMP-05 | Đo một lần ở chế độ FORCED |
| ICM-06 | Chân ngắt INT → PB1 | BMP-06 | Chế độ NORMAL, đo ODR (50 Hz) |
| ICM-07 | Self-test của nhà sản xuất (so với OTP) | BMP-07 | Ngắt data-ready → PB10 |
| ICM-08 | Hiệu chuẩn bias gyro, đo nhiễu | BMP-08 | Bộ đếm `SENSORTIME` |
| ICM-09 | FIFO (gói 14 byte) | BMP-09 | Nhiễu áp suất khi tắt IIR và khi IIR = 15 |
| ICM-10 | 4 dải đo: ±2/4/8/16 g, ±250…2000 dps | BMP-10 | FIFO (khung P+T) |
| | | BMP-11 | Phát hiện cấu hình OSR/ODR sai |

Khi một mục `FAIL`, firmware in gợi ý. Ví dụ: `WHO_AM_I = 0xFF` thường do đứt dây MISO/CS; nếu chân INT không có xung, kiểm tra dây PB1/PB10.

### 5.4. Menu sau khi test

| Lệnh | Tác dụng |
|---|---|
| `h` | Hiện menu |
| `t` / `1` / `2` | Chạy lại toàn bộ test / chỉ ICM / chỉ BMP |
| `i` | Stream accel [g], gyro [dps], nhiệt độ (theo trục chip) |
| `b` | Stream áp suất, nhiệt độ, độ cao tuyệt đối/tương đối |
| `f` | Stream góc Roll/Pitch/Yaw (lọc Mahony), góc từ accel, độ cao đã lọc |
| `a` / `x` | Stream tất cả / dừng stream |
| `g` | Hiệu chuẩn gyro (giữ yên) |
| `l` | Hiệu chuẩn accel khi đặt phẳng; in giá trị để chép vào `ICM_ACCEL_BIAS_*` trong `icm_Cfg.h` |
| `r` | Đổi dải đo ICM |
| `z` | Lấy vị trí hiện tại làm độ cao 0 m |
| `c` | Bật/tắt định dạng CSV để vẽ đồ thị |
| `+` / `-` | Đổi tốc độ stream (5–50 Hz) |

Kiểm tra chiều trục bằng lệnh `f`: ngóc mũi lên thì Pitch phải dương, nghiêng cạnh phải xuống thì Roll phải dương. Nếu sai, sửa `AHRS_BODY_*` trong `ahrs_Cfg.h`. Mặc định giả định chip nằm phẳng, mặt chip hướng lên, mũi tên X hướng về mũi máy bay.

## 6. Chạy thử motor bằng Keil uVision

Target `test` trong [project Keil](../firmware/keil/UAV.uvprojx) phát PWM 50 Hz từ TIM2 tới bốn ESC. Tín hiệu PWM có độ rộng xung 1000–2000 µs; cấu hình thử bench giới hạn tối đa `BENCH_SAFE_MAX_PULSE_US` = 2000 µs, bước `BENCH_SAFE_STEP_US` = 10 µs (trong [motor_bench.c](../firmware/src/diagnostics/motor_bench.c)). Chọn `APP_MODE_MOTOR_BENCH` trong [app_Cfg.h](../firmware/src/app/app_Cfg.h). Build và nạp bằng ST-Link. ESC phải được cấu hình nhận PWM.

| Motor | Chân tín hiệu STM32 |
|---|---|
| 1 | PA0 |
| 2 | PA1 |
| 3 | PA2 |
| 4 | PA3 |

Nối dây tín hiệu ESC 1/2/3/4 lần lượt tới PA0/PA1/PA2/PA3. Nối GND tín hiệu STM32–ESC chung. UART1 dùng 115200 baud, 8-N-1: TX adapter → PA10/RX STM32, RX adapter → PA9/TX STM32, GND chung. Mở terminal UART và gửi từng lệnh:

| Lệnh | Tác dụng |
|---|---|
| `a` | Chọn chế độ cả bốn motor và dừng tất cả. Lần `+` đầu áp dụng đồng thời các xung bench đã đo: M1=1165, M2=1150, M3=1165, M4=1343 µs. Các lần `+`/`-` tiếp theo tăng/giảm cùng một offset 10 µs cho cả bốn bằng ramp mềm. |
| `s` | Chọn chế độ thử riêng một motor và dừng tất cả. |
| `1`–`4` | Chọn motor 1–4. Đổi lựa chọn sẽ dừng trước đó; nhập số trong chế độ cả bốn sẽ dừng tất cả và chuyển sang thử riêng. |
| `+` hoặc `=` | Ở chế độ riêng, lần đầu áp dụng ngưỡng đã đo của motor đang chọn; các lần sau tăng 10 µs. Ở chế độ `a`, lần đầu áp dụng các ngưỡng riêng đồng thời; các lần sau tăng offset 10 µs. Giới hạn xung lớn nhất là 2000 µs. |
| `-` hoặc `_` | Giảm xung 10 µs; chế độ riêng dừng tại 1000 µs, còn chế độ `a` dừng cả bốn khi đã về ngưỡng khởi động hoặc thấp hơn một bước. |
| `0` hoặc phím cách | Dừng tất cả motor ngay lập tức. |

Khi khởi động, firmware giữ xung tối thiểu 1000 µs trong 2 giây để ESC arm; sau đó UART báo `UAV UART READY`. Lần khởi động đầu tiên ở chế độ `ALL` áp dụng các ngưỡng đo đồng thời để giảm độ trễ giữa các motor; những lần tăng/giảm tiếp theo dùng ramp tối đa 5 µs mỗi 5 ms lên và 10 µs mỗi 5 ms xuống. Lệnh dừng khẩn cấp đặt ngay tất cả đầu ra về 1000 µs. Telemetry mỗi 250 ms hiển thị xung thực tế/mục tiêu (µs) của motor đang chọn hoặc cả bốn motor ở chế độ `ALL`. Các ngưỡng riêng ở chế độ bench là số đo thực nghiệm, không bảo đảm cùng RPM/lực đẩy và **không dùng để bay**.

Cấu hình clock hiện tại trong `system_stm32f10x.c` giả định thạch anh HSE 8 MHz để chạy CPU ở 72 MHz. Xác nhận tần số thạch anh trên đúng board và bảo đảm `HSE_VALUE` khớp; `SystemCoreClockUpdate()` tính theo cấu hình, không đo tần số thạch anh thực tế. Tín hiệu ESC phải là ngõ vào tương thích mức logic 3,3 V; không để tín hiệu bị kéo lên 5 V hoặc bị ESC đẩy ngược vào GPIO. Điện trở nối tiếp 100–330 Ω có thể giúp hạn chế dòng xung, nhưng không thay thế mạch chuyển mức/bảo vệ nếu tín hiệu vượt mức cho phép. Đi dây GND tín hiệu chung và tránh cho dòng motor công suất chạy qua đường mass logic. **Tháo toàn bộ cánh quạt, cố định khung và sẵn sàng ngắt pin trước khi cấp nguồn hoặc gửi lệnh chạy.** ESC MAMBA F40 MK2 không có BEC; dùng nguồn phù hợp riêng cho STM32/Raspberry Pi.

## 7. Chế độ cân bằng (`APP_MODE_FLIGHT`)

**Tháo toàn bộ cánh quạt khi thử lần đầu.** Khi chỉnh PID, gắn UAV lên giá có trục quay một chiều trước khi thử bay.

- **Vòng điều khiển 500 Hz:** đọc ICM, lọc thông thấp gyro (PT1 80 Hz), lọc Mahony ra Roll/Pitch, rồi PID tầng (góc → tốc độ góc → mixer Quad X). PWM ESC chạy ở 400 Hz.
- **Thứ tự motor:** M1 trước-phải, M2 trước-trái, M3 sau-phải, M4 sau-trái (mục 1.2). Chiều quay cánh khai báo trong `flight_Cfg.h` (mặc định kiểu "props in").
- **An toàn:**
  - Chỉ ARM khi ga = 0 và góc nghiêng < 20°.
  - Phím cách, `0` hoặc `K` cắt motor ngay.
  - Tự DISARM khi nghiêng quá 60° (lật), khi lỗi đọc ICM, hoặc khi ga bằng 0 quá 15 s.
  - Có thể bật failsafe mất UART (`FLIGHT_LINK_TIMEOUT_MS`) khi điều khiển bằng Raspberry Pi.

| Lệnh | Tác dụng |
|---|---|
| `A` | ARM |
| phím cách / `0` / `K` | DISARM ngay |
| `+` / `-` / `m` | Ga ±1% / ga = 0 |
| `w` `s` / `a` `d` / `q` `e` / `x` | Góc pitch / góc roll / tốc độ yaw đặt / đưa về 0 |
| `T` | DRY-RUN: tính mixer nhưng không quay motor |
| `c` / `l` / `z` | Hiệu chuẩn gyro / accel / đặt độ cao 0 m |
| `#RP kp ki kd`, `#Y kp ki kd`, `#A kp`, `#?` | Chỉnh hoặc xem PID qua UART (nhấn Enter để gửi) |

Trước khi cấp pin và quay motor, bật `T` và nghiêng UAV bằng tay để kiểm tra mixer: phía bị hạ thấp phải có xung motor tăng lên. Chỉnh PID theo thứ tự: tăng `RP kp` tới khi bắt đầu dao động rồi giảm khoảng 30%; tăng `kd` để giảm vọt lố; sau đó tăng `ki` để hết trôi. Giá trị trong `flight_Cfg.h` chỉ là điểm khởi đầu an toàn.
